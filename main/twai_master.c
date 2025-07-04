/**
 * @author LiangS
 * @date 2025/7/4
 * @file twai_master.c
 * @brief TWAI主节点程序，用于控制电机，通过CAN总线与从节点通信。
 * @details
 * 该程序实现以下功能：
 * 1. 持续监听从节点的CMD_ID_SLAVE_HEARTBEAT、CMD_ID_GET_ENCODER_ESTIMATES、CMD_ID_GET_IQ消息，并保存成MotorStatus结构体。
 * 2. 提供各类接口，包含电机控制和状态获取。
 * @note
 * - 依赖Espressif的TWAI驱动和FreeRTOS库。
 * - 确保硬件连接正确，GPIO配置需与实际硬件匹配。
 * - 心跳消息的Life值用于检测通信稳定性，范围为0-255。
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_err.h"
#include "esp_log.h"
#include "driver/twai.h"

/* ------------------------- 宏定义 ------------------------- */

/** @brief 发送GPIO引脚编号，由配置文件提供 */
#define TX_GPIO_NUM             CONFIG_EXAMPLE_TX_GPIO_NUM
/** @brief 接收GPIO引脚编号，由配置文件提供 */
#define RX_GPIO_NUM             CONFIG_EXAMPLE_RX_GPIO_NUM
/** @brief 日志标签，用于标识日志来源 */
#define EXAMPLE_TAG             "TWAI Master"

/** @brief 电机节点ID，默认设置为0x00，可根据实际电机NODE_ID调整 */
#define AXIS_NODE_ID            0x00

/* CMD_ID定义 */
#define CMD_ID_SLAVE_HEARTBEAT       0x01   ///< 心跳消息，周期性发送，包含电机状态
#define CMD_ID_ESTOP                 0x02   ///< 紧急停机指令，立即停止电机
#define CMD_ID_SET_AXIS_STATE        0x07   ///< 设置轴状态，例如进入闭环控制
#define CMD_ID_GET_ENCODER_ESTIMATES 0x09   ///< 获取编码器估计值（位置、速度）
#define CMD_ID_GET_IQ                0x14   ///< 获取Q轴电流（设定值和测量值）
#define CMD_ID_REBOOT                0x16   ///< 触发电机重启
#define CMD_ID_CLEAR_ERRORS          0x18   ///< 清除所有错误和异常
#define CMD_ID_SET_CONTROLLER_MODE   0x0B   ///< 设置控制模式和输入模式
#define CMD_ID_SET_INPUT_POS         0x0C   ///< 设置位置目标值及前馈
#define CMD_ID_SET_INPUT_VEL         0x0D   ///< 设置速度目标值及力矩前馈
#define CMD_ID_SET_INPUT_TORQUE      0x0E   ///< 设置力矩目标值

/**
 * @brief 生成11位CAN ID
 * @param node 电机节点ID（6位，0x00-0x3F）
 * @param cmd 命令ID（5位，0x00-0x1F）
 * @return 11位CAN ID，格式为 (node << 5) | cmd
 */
#define CAN_ID(node, cmd) (((node & 0x3F) << 5) | (cmd & 0x1F))

/* ------------------------- 全局配置 ------------------------- */

/** @brief TWAI时序配置，设置为500kbps通信速率 */
static const twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
/** @brief TWAI过滤器配置，接受所有消息 */
static const twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
/** @brief TWAI通用配置，指定发送和接收GPIO，工作在正常模式 */
static const twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(TX_GPIO_NUM, RX_GPIO_NUM, TWAI_MODE_NORMAL);

/** @brief TWAI消息格式，初始化为标准帧、数据帧、8字节数据长度 */
static twai_message_t twai_msg = {
    .extd = 0,          ///< 使用标准帧（11位ID）
    .rtr = 0,           ///< 数据帧（非远程帧）
    .ss = 0,            ///< 非单次发送
    .self = 0,          ///< 非自发自收
    .dlc_non_comp = 0,  ///< 数据长度兼容模式
    .data_length_code = 8,  ///< 默认8字节数据
    .identifier = 0,    ///< CAN ID，动态设置
    .data = {0}         ///< 数据缓冲区，动态填充
};

/* ------------------------- 数据结构 ------------------------- */

/**
 * @brief 电机状态结构体，存储从节点返回的状态信息
 */
typedef struct {
    uint32_t axis_error;     ///< 驱动异常码（odrv0.axis0.error），4字节
    uint8_t axis_state;      ///< 驱动器状态（odrv0.axis0.current_state），1字节
    uint8_t flags;           ///< 状态标志位，1字节，bit0:电机错误，bit1:编码器错误，bit2:控制器错误，bit3:系统错误，bit7:轨迹完成
    uint8_t reserved;        ///< 保留字节，1字节，暂未使用
    uint8_t life;            ///< 心跳计数，1字节，范围0-255，每次心跳递增1
    float pos_estimate;      ///< 位置估计值，单位：rev（转数）
    float vel_estimate;      ///< 速度估计值，单位：rev/s（转/秒）
    float iq_setpoint;       ///< Q轴电流设定值，单位：A（安培）
    float iq_measured;       ///< Q轴电流测量值，单位：A（安培）
    bool living;             ///< 通信状态，1表示心跳Life连续，0表示心跳丢失
} MotorStatus;

/** @brief 全局指针，指向当前电机状态实例 */
static MotorStatus *g_motor_status = NULL;
/** @brief 互斥锁，用于保护MotorStatus的读写操作，确保线程安全 */
static SemaphoreHandle_t motor_status_mutex = NULL;

/* ------------------------- 函数定义 ------------------------- */

/**
 * @brief 获取电机状态（非线程安全版本）
 * @param status 输入的电机状态指针，通常为g_motor_status
 * @param output 输出缓冲区，用于存储状态副本
 * @return esp_err_t ESP_OK表示成功，ESP_ERR_INVALID_ARG表示参数无效
 */
esp_err_t get_motor_status(MotorStatus *status, MotorStatus *output) {
    if (status == NULL || output == NULL) {
        ESP_LOGE(EXAMPLE_TAG, "无效的状态指针");
        return ESP_ERR_INVALID_ARG;
    }
    *output = *status;  // 复制状态到输出缓冲区
    return ESP_OK;
}

/**
 * @brief 获取当前电机状态（线程安全版本）
 * @param output 用于存储电机状态的指针，调用者需分配内存
 * @return esp_err_t
 *         - ESP_OK: 成功获取状态
 *         - ESP_ERR_INVALID_ARG: 输出指针为空
 *         - ESP_ERR_INVALID_STATE: 互斥锁未初始化
 * @note 使用互斥锁保护状态读取，确保多任务环境下的数据一致性
 */
esp_err_t get_current_motor_status(MotorStatus *output) {
    if (output == NULL) {
        ESP_LOGE(EXAMPLE_TAG, "输出指针为空");
        return ESP_ERR_INVALID_ARG;
    }
    if (motor_status_mutex == NULL) {
        ESP_LOGE(EXAMPLE_TAG, "互斥锁未初始化");
        return ESP_ERR_INVALID_STATE;
    }

    // 加锁以保护共享资源
    xSemaphoreTake(motor_status_mutex, portMAX_DELAY);
    *output = *g_motor_status;  // 复制全局状态到输出
    xSemaphoreGive(motor_status_mutex);  // 释放锁

    return ESP_OK;
}

/**
 * @brief 设置电机控制模式和输入模式
 * @param control_mode 控制模式（0x01:力矩控制, 0x02:速度控制, 0x03:位置控制）
 * @param input_mode 输入模式（0x01:直接控制, 0x02:速度斜坡, 0x03:位置滤波, 0x06:力矩斜坡）
 * @return esp_err_t ESP_OK表示成功，否则返回TWAI驱动错误码
 */
esp_err_t set_controller_mode(uint8_t control_mode, uint8_t input_mode) {
    twai_msg.identifier = CAN_ID(AXIS_NODE_ID, CMD_ID_SET_CONTROLLER_MODE);  // 设置CAN ID
    memset(twai_msg.data, 0x00, 8);  // 清零数据缓冲区
    twai_msg.data[0] = control_mode;  // 设置控制模式
    twai_msg.data[4] = input_mode;    // 设置输入模式
    ESP_LOGI(EXAMPLE_TAG, "设置控制模式为0x%02X, 输入模式为0x%02X, CAN ID: 0x%03X",
             control_mode, input_mode, twai_msg.identifier);
    esp_err_t ret = twai_transmit(&twai_msg, portMAX_DELAY);  // 发送消息
    if (ret != ESP_OK) {
        ESP_LOGE(EXAMPLE_TAG, "设置控制模式失败: %s", esp_err_to_name(ret));
    }
    return ret;
}

/**
 * @brief 设置电机轴状态，通常用于进入闭环控制
 * @return esp_err_t ESP_OK表示成功，否则返回TWAI驱动错误码
 * @note 默认设置轴状态为0x08（闭环控制）
 */
esp_err_t set_axis_state() {
    twai_msg.identifier = CAN_ID(AXIS_NODE_ID, CMD_ID_SET_AXIS_STATE);  // 设置CAN ID
    memset(twai_msg.data, 0x00, 8);  // 清零数据缓冲区
    twai_msg.data[0] = 0x08;         // 进入闭环控制状态
    ESP_LOGI(EXAMPLE_TAG, "进入闭环控制状态, CAN ID: 0x%03X", twai_msg.identifier);
    esp_err_t ret = twai_transmit(&twai_msg, portMAX_DELAY);  // 发送消息
    if (ret != ESP_OK) {
        ESP_LOGE(EXAMPLE_TAG, "设置轴状态失败: %s", esp_err_to_name(ret));
    }
    return ret;
}

/**
 * @brief 设置位置目标值、速度前馈和力矩前馈
 * @param input_pos 目标位置，单位：rev（转数）
 * @param vel_ff 速度前馈，单位：编码器计数/秒
 * @param torque_ff 力矩前馈，单位：编码器计数
 * @return esp_err_t ESP_OK表示成功，否则返回TWAI驱动错误码
 * @note 位置值使用IEEE 754浮点数格式，速度和力矩前馈为16位整数
 */
esp_err_t set_input_pos(float input_pos, int16_t vel_ff, int16_t torque_ff) {
    twai_msg.identifier = CAN_ID(AXIS_NODE_ID, CMD_ID_SET_INPUT_POS);  // 设置CAN ID
    uint32_t ieee754_pos;
    memcpy(&ieee754_pos, &input_pos, sizeof(float));  // 转换为IEEE 754格式
    twai_msg.data[0] = (ieee754_pos >> 0) & 0xFF;    // 位置低字节
    twai_msg.data[1] = (ieee754_pos >> 8) & 0xFF;
    twai_msg.data[2] = (ieee754_pos >> 16) & 0xFF;
    twai_msg.data[3] = (ieee754_pos >> 24) & 0xFF;   // 位置高字节
    twai_msg.data[4] = (vel_ff >> 0) & 0xFF;         // 速度前馈低字节
    twai_msg.data[5] = (vel_ff >> 8) & 0xFF;         // 速度前馈高字节
    twai_msg.data[6] = (torque_ff >> 0) & 0xFF;      // 力矩前馈低字节
    twai_msg.data[7] = (torque_ff >> 8) & 0xFF;      // 力矩前馈高字节
    ESP_LOGI(EXAMPLE_TAG, "设置位置目标值: %.2f rev, 速度前馈: %d, 力矩前馈: %d, CAN ID: 0x%03X",
             input_pos, vel_ff, torque_ff, twai_msg.identifier);
    esp_err_t ret = twai_transmit(&twai_msg, portMAX_DELAY);  // 发送消息
    if (ret != ESP_OK) {
        ESP_LOGE(EXAMPLE_TAG, "设置位置失败: %s", esp_err_to_name(ret));
    }
    return ret;
}

/**
 * @brief 设置速度目标值和力矩前馈
 * @param input_vel 目标速度，单位：rev/s（转/秒）
 * @param torque_ff 力矩前馈，单位：N.m（牛顿米）
 * @return esp_err_t ESP_OK表示成功，否则返回TWAI驱动错误码
 * @note 速度和力矩前馈均使用IEEE 754浮点数格式
 */
esp_err_t set_input_vel(float input_vel, float torque_ff) {
    twai_msg.identifier = CAN_ID(AXIS_NODE_ID, CMD_ID_SET_INPUT_VEL);  // 设置CAN ID
    uint32_t ieee754_vel, ieee754_ff;
    memcpy(&ieee754_vel, &input_vel, sizeof(float));  // 速度转换为IEEE 754
    memcpy(&ieee754_ff, &torque_ff, sizeof(float));   // 力矩转换为IEEE 754
    twai_msg.data[0] = (ieee754_vel >> 0) & 0xFF;    // 速度低字节
    twai_msg.data[1] = (ieee754_vel >> 8) & 0xFF;
    twai_msg.data[2] = (ieee754_vel >> 16) & 0xFF;
    twai_msg.data[3] = (ieee754_vel >> 24) & 0xFF;   // 速度高字节
    twai_msg.data[4] = (ieee754_ff >> 0) & 0xFF;     // 力矩低字节
    twai_msg.data[5] = (ieee754_ff >> 8) & 0xFF;
    twai_msg.data[6] = (ieee754_ff >> 16) & 0xFF;
    twai_msg.data[7] = (ieee754_ff >> 24) & 0xFF;    // 力矩高字节
    ESP_LOGI(EXAMPLE_TAG, "设置速度目标值: %.2f rev/s, 力矩前馈: %.2f Nm, CAN ID: 0x%03X",
             input_vel, torque_ff, twai_msg.identifier);
    esp_err_t ret = twai_transmit(&twai_msg, portMAX_DELAY);  // 发送消息
    if (ret != ESP_OK) {
        ESP_LOGE(EXAMPLE_TAG, "设置速度失败: %s", esp_err_to_name(ret));
    }
    return ret;
}

/**
 * @brief 设置力矩目标值
 * @param torque_value 目标力矩，单位：N.m（牛顿米）
 * @return esp_err_t ESP_OK表示成功，否则返回TWAI驱动错误码
 * @note 力矩值使用IEEE 754浮点数格式，后4字节清零
 */
esp_err_t set_input_torque(float torque_value) {
    twai_msg.identifier = CAN_ID(AXIS_NODE_ID, CMD_ID_SET_INPUT_TORQUE);  // 设置CAN ID
    uint32_t ieee754_value;
    memcpy(&ieee754_value, &torque_value, sizeof(float));  // 转换为IEEE 754
    twai_msg.data[0] = (ieee754_value >> 0) & 0xFF;      // 力矩低字节
    twai_msg.data[1] = (ieee754_value >> 8) & 0xFF;
    twai_msg.data[2] = (ieee754_value >> 16) & 0xFF;
    twai_msg.data[3] = (ieee754_value >> 24) & 0xFF;     // 力矩高字节
    memset(twai_msg.data + 4, 0x00, 4);                  // 后4字节清零
    ESP_LOGI(EXAMPLE_TAG, "设置力矩目标值: %.2f N.m, CAN ID: 0x%03X", torque_value, twai_msg.identifier);
    esp_err_t ret = twai_transmit(&twai_msg, portMAX_DELAY);  // 发送消息
    if (ret != ESP_OK) {
        ESP_LOGE(EXAMPLE_TAG, "设置力矩失败: %s", esp_err_to_name(ret));
    }
    return ret;
}

/**
 * @brief 发送紧急停机指令
 * @return esp_err_t ESP_OK表示成功，否则返回TWAI驱动错误码
 * @note 无参数，数据字段全清零
 */
esp_err_t estop() {
    twai_msg.identifier = CAN_ID(AXIS_NODE_ID, CMD_ID_ESTOP);  // 设置CAN ID
    memset(twai_msg.data, 0x00, 8);  // 清零数据
    ESP_LOGI(EXAMPLE_TAG, "发送紧急停机指令, CAN ID: 0x%03X", twai_msg.identifier);
    esp_err_t ret = twai_transmit(&twai_msg, portMAX_DELAY);  // 发送消息
    if (ret != ESP_OK) {
        ESP_LOGE(EXAMPLE_TAG, "紧急停机失败: %s", esp_err_to_name(ret));
    }
    return ret;
}

/**
 * @brief 清除所有错误和异常
 * @return esp_err_t ESP_OK表示成功，否则返回TWAI驱动错误码
 * @note 无参数，数据字段全清零
 */
esp_err_t clear_errors() {
    twai_msg.identifier = CAN_ID(AXIS_NODE_ID, CMD_ID_CLEAR_ERRORS);  // 设置CAN ID
    memset(twai_msg.data, 0x00, 8);  // 清零数据
    ESP_LOGI(EXAMPLE_TAG, "发送清除错误指令, CAN ID: 0x%03X", twai_msg.identifier);
    esp_err_t ret = twai_transmit(&twai_msg, portMAX_DELAY);  // 发送消息
    if (ret != ESP_OK) {
        ESP_LOGE(EXAMPLE_TAG, "清除错误失败: %s", esp_err_to_name(ret));
    }
    return ret;
}

/**
 * @brief 触发电机重启
 * @return esp_err_t ESP_OK表示成功，否则返回TWAI驱动错误码
 * @note 无参数，数据字段全清零
 */
esp_err_t reboot() {
    twai_msg.identifier = CAN_ID(AXIS_NODE_ID, CMD_ID_REBOOT);  // 设置CAN ID
    memset(twai_msg.data, 0x00, 8);  // 清零数据
    ESP_LOGI(EXAMPLE_TAG, "发送重启指令, CAN ID: 0x%03X", twai_msg.identifier);
    esp_err_t ret = twai_transmit(&twai_msg, portMAX_DELAY);  // 发送消息
    if (ret != ESP_OK) {
        ESP_LOGE(EXAMPLE_TAG, "重启失败: %s", esp_err_to_name(ret));
    }
    return ret;
}

/**
 * @brief TWAI接收任务，处理从节点发送的CAN消息
 * @param pvParameters 指向MotorStatus结构体的指针，用于存储接收到的状态
 * @details
 * - 持续接收CAN消息，处理心跳、编码器估计值和电流数据。
 * - 更新全局MotorStatus结构体，并使用互斥锁确保线程安全。
 * - 检测心跳消息的Life值是否连续，更新living字段。
 * @note
 * - 每秒打印一次状态日志（当前注释掉，可取消注释以调试）。
 * - 心跳消息的Life值用于检测通信稳定性，连续则living=1，否则living=0。
 */
void twai_receive_task(void *pvParameters) {
    MotorStatus *status = (MotorStatus *)pvParameters;  // 获取状态指针
    // TickType_t last_print_time = 0;  // 上次打印时间
    static uint8_t last_life = 255;  // 上次心跳的Life值，初始化为255（表示未接收）
    while (1) {
        twai_message_t rx_msg;
        // 接收CAN消息，超时100ms
        if (twai_receive(&rx_msg, pdMS_TO_TICKS(100)) == ESP_OK) {
            // 每秒打印一次状态（调试用，当前注释掉）
            /*
            TickType_t current_time = xTaskGetTickCount();
            if ((current_time - last_print_time) >= pdMS_TO_TICKS(1000)) {
                ESP_LOGI(EXAMPLE_TAG, "Combined Data (every 1s):");
                ESP_LOGI(EXAMPLE_TAG, "  Axis_Error: 0x%08X", status->axis_error);
                ESP_LOGI(EXAMPLE_TAG, "  Axis_State: %u", status->axis_state);
                ESP_LOGI(EXAMPLE_TAG, "  Flags: motor_error=%d, encoder_error=%d, controller_error=%d, system_error=%d, trajectory_done=%d",
                         (status->flags & 0x01) != 0, (status->flags & 0x02) != 0, (status->flags & 0x04) != 0,
                         (status->flags & 0x08) != 0, (status->flags & 0x80) != 0);
                ESP_LOGI(EXAMPLE_TAG, "  Reserved: 0x%02X", status->reserved);
                ESP_LOGI(EXAMPLE_TAG, "  Life: %u", status->life);
                ESP_LOGI(EXAMPLE_TAG, "  Pos_Estimate: %.2f rev", status->pos_estimate);
                ESP_LOGI(EXAMPLE_TAG, "  Vel_Estimate: %.2f rev/s", status->vel_estimate);
                ESP_LOGI(EXAMPLE_TAG, "  Iq_Setpoint: %f A", status->iq_setpoint);
                ESP_LOGI(EXAMPLE_TAG, "  Iq_Measured: %f A", status->iq_measured);
                ESP_LOGI(EXAMPLE_TAG, "  Living: %d", status->lives);
                last_print_time = current_time;
            }
            */

            // 加锁保护全局状态
            xSemaphoreTake(motor_status_mutex, portMAX_DELAY);

            // 处理心跳消息
            if (rx_msg.identifier == CAN_ID(AXIS_NODE_ID, CMD_ID_SLAVE_HEARTBEAT) && rx_msg.data_length_code >= 8) {
                g_motor_status->axis_error = (rx_msg.data[0] << 0) | (rx_msg.data[1] << 8) |
                                            (rx_msg.data[2] << 16) | (rx_msg.data[3] << 24);  // 解析错误码
                g_motor_status->axis_state = rx_msg.data[4];  // 解析轴状态
                g_motor_status->flags = rx_msg.data[5];       // 解析标志位
                g_motor_status->reserved = rx_msg.data[6];    // 解析保留字节
                g_motor_status->life = rx_msg.data[7];        // 解析Life值

                // 检查Life连续性
                uint8_t current_life = rx_msg.data[7];
                if (last_life == 255 || current_life == last_life + 1 || (last_life == 255 && current_life == 0)) {
                    g_motor_status->living = 1;  // Life连续，通信稳定
                } else {
                    g_motor_status->living = 0;  // Life不连续，说明心跳丢失
                    ESP_LOGW(EXAMPLE_TAG, "心跳消息丢失，last_life=%u, current_life=%u", last_life, current_life);
                }
                last_life = current_life;  // 更新last_life
            }
            // 处理编码器估计值
            else if (rx_msg.identifier == CAN_ID(AXIS_NODE_ID, CMD_ID_GET_ENCODER_ESTIMATES) && rx_msg.data_length_code >= 8) {
                memcpy(&g_motor_status->pos_estimate, rx_msg.data, sizeof(float));      // 解析位置估计
                memcpy(&g_motor_status->vel_estimate, rx_msg.data + 4, sizeof(float));  // 解析速度估计
            }
            // 处理电流数据
            else if (rx_msg.identifier == CAN_ID(AXIS_NODE_ID, CMD_ID_GET_IQ) && rx_msg.data_length_code >= 8) {
                memcpy(&g_motor_status->iq_setpoint, rx_msg.data, sizeof(float));      // 解析电流设定值
                memcpy(&g_motor_status->iq_measured, rx_msg.data + 4, sizeof(float));  // 解析电流测量值
            }

            xSemaphoreGive(motor_status_mutex);  // 释放锁
        }
    }
}

/**
 * @brief TWAI发送任务，执行测试序列，发送控制命令并打印状态
 * @param arg 未使用，传入NULL
 * @details
 * - 执行一系列控制命令：设置控制模式、进入闭环控制、设置力矩、紧急停机、清除错误、重启。
 * - 每次命令后获取并打印电机状态，观察效果。
 * - 包含延时以确保命令执行和状态更新。
 * @note
 * - 控制模式：0x01(力矩控制), 0x02(速度控制), 0x03(位置控制)
 * - 输入模式：0x01(直接控制), 0x02(速度斜坡), 0x03(位置滤波), 0x06(力矩斜坡)
 */
static void twai_transmit_task(void *arg) {
    esp_err_t ret;

    MotorStatus current_status;
    // 获取初始状态
    ret = get_current_motor_status(&current_status);
    if (ret == ESP_OK) {
        ESP_LOGI("MotorStatus", "--------------------- 电机状态 ---------------------");
        ESP_LOGI("MotorStatus", "错误码（axis_error）: 0x%08X", current_status.axis_error);
        ESP_LOGI("MotorStatus", "当前状态（axis_state）: %u", current_status.axis_state);
        ESP_LOGI("MotorStatus", "标志位（flags）: 电机错误=%d, 编码器错误=%d, 控制器错误=%d, 系统错误=%d, 轨迹完成=%d",
                 (current_status.flags & 0x01) ? 1 : 0,  // bit0: 电机错误
                 (current_status.flags & 0x02) ? 1 : 0,  // bit1: 编码器错误
                 (current_status.flags & 0x04) ? 1 : 0,  // bit2: 控制器错误
                 (current_status.flags & 0x08) ? 1 : 0,  // bit3: 系统错误
                 (current_status.flags & 0x80) ? 1 : 0); // bit7: 轨迹完成
        ESP_LOGI("MotorStatus", "保留字段（reserved）: 0x%02X", current_status.reserved);
        ESP_LOGI("MotorStatus", "心跳计数（life）: %u", current_status.life);
        ESP_LOGI("MotorStatus", "位置估计值（pos_estimate）: %.2f rev", current_status.pos_estimate);
        ESP_LOGI("MotorStatus", "速度估计值（vel_estimate）: %.2f rev/s", current_status.vel_estimate);
        ESP_LOGI("MotorStatus", "电流设定值（iq_setpoint）: %.2f A", current_status.iq_setpoint);
        ESP_LOGI("MotorStatus", "电流测量值（iq_measured）: %.2f A", current_status.iq_measured);
        ESP_LOGI("MotorStatus", "通信状态（living）: %d", current_status.living);
        ESP_LOGI("MotorStatus", "--------------------------------------------------");
    } else {
        ESP_LOGE("MotorStatus", "获取电机状态失败，错误码: %s", esp_err_to_name(ret));
    }

    // 设置控制模式为力矩控制，输入模式为力矩斜坡
    ret = set_controller_mode(0x01, 0x06);
    if (ret == ESP_OK) {
        ESP_LOGI(EXAMPLE_TAG, "控制模式设置成功");
    }

    // 获取设置后的状态
    ret = get_current_motor_status(&current_status);
    if (ret == ESP_OK) {
        ESP_LOGI("MotorStatus", "--------------------- 电机状态 ---------------------");
        ESP_LOGI("MotorStatus", "错误码（axis_error）: 0x%08X", current_status.axis_error);
        ESP_LOGI("MotorStatus", "当前状态（axis_state）: %u", current_status.axis_state);
        ESP_LOGI("MotorStatus", "标志位（flags）: 电机错误=%d, 编码器错误=%d, 控制器错误=%d, 系统错误=%d, 轨迹完成=%d",
                 (current_status.flags & 0x01) ? 1 : 0,
                 (current_status.flags & 0x02) ? 1 : 0,
                 (current_status.flags & 0x04) ? 1 : 0,
                 (current_status.flags & 0x08) ? 1 : 0,
                 (current_status.flags & 0x80) ? 1 : 0);
        ESP_LOGI("MotorStatus", "保留字段（reserved）: 0x%02X", current_status.reserved);
        ESP_LOGI("MotorStatus", "心跳计数（life）: %u", current_status.life);
        ESP_LOGI("MotorStatus", "位置估计值（pos_estimate）: %.2f rev", current_status.pos_estimate);
        ESP_LOGI("MotorStatus", "速度估计值（vel_estimate）: %.2f rev/s", current_status.vel_estimate);
        ESP_LOGI("MotorStatus", "电流设定值（iq_setpoint）: %.2f A", current_status.iq_setpoint);
        ESP_LOGI("MotorStatus", "电流测量值（iq_measured）: %.2f A", current_status.iq_measured);
        ESP_LOGI("MotorStatus", "通信状态（living）: %d", current_status.living);
        ESP_LOGI("MotorStatus", "--------------------------------------------------");
    } else {
        ESP_LOGE("MotorStatus", "获取电机状态失败，错误码: %s", esp_err_to_name(ret));
    }

    // 进入闭环控制状态
    ret = set_axis_state();
    if (ret == ESP_OK) {
        ESP_LOGI(EXAMPLE_TAG, "轴状态设置成功");
    }

    // 获取闭环控制后的状态
    ret = get_current_motor_status(&current_status);
    if (ret == ESP_OK) {
        ESP_LOGI("MotorStatus", "--------------------- 电机状态 ---------------------");
        ESP_LOGI("MotorStatus", "错误码（axis_error）: 0x%08X", current_status.axis_error);
        ESP_LOGI("MotorStatus", "当前状态（axis_state）: %u", current_status.axis_state);
        ESP_LOGI("MotorStatus", "标志位（flags）: 电机错误=%d, 编码器错误=%d, 控制器错误=%d, 系统错误=%d, 轨迹完成=%d",
                 (current_status.flags & 0x01) ? 1 : 0,
                 (current_status.flags & 0x02) ? 1 : 0,
                 (current_status.flags & 0x04) ? 1 : 0,
                 (current_status.flags & 0x08) ? 1 : 0,
                 (current_status.flags & 0x80) ? 1 : 0);
        ESP_LOGI("MotorStatus", "保留字段（reserved）: 0x%02X", current_status.reserved);
        ESP_LOGI("MotorStatus", "心跳计数（life）: %u", current_status.life);
        ESP_LOGI("MotorStatus", "位置估计值（pos_estimate）: %.2f rev", current_status.pos_estimate);
        ESP_LOGI("MotorStatus", "速度估计值（vel_estimate）: %.2f rev/s", current_status.vel_estimate);
        ESP_LOGI("MotorStatus", "电流设定值（iq_setpoint）: %.2f A", current_status.iq_setpoint);
        ESP_LOGI("MotorStatus", "电流测量值（iq_measured）: %.2f A", current_status.iq_measured);
        ESP_LOGI("MotorStatus", "通信状态（living）: %d", current_status.living);
        ESP_LOGI("MotorStatus", "--------------------------------------------------");
    } else {
        ESP_LOGE("MotorStatus", "获取电机状态失败，错误码: %s", esp_err_to_name(ret));
    }

    // 设置力矩目标值
    ret = set_input_torque(0.5);
    if (ret == ESP_OK) {
        ESP_LOGI(EXAMPLE_TAG, "力矩设置成功");
    }

    // 等待5秒，观察力矩控制效果
    vTaskDelay(pdMS_TO_TICKS(5000));

    // 获取力矩设置后的状态
    ret = get_current_motor_status(&current_status);
    if (ret == ESP_OK) {
        ESP_LOGI("MotorStatus", "--------------------- 电机状态 ---------------------");
        ESP_LOGI("MotorStatus", "错误码（axis_error）: 0x%08X", current_status.axis_error);
        ESP_LOGI("MotorStatus", "当前状态（axis_state）: %u", current_status.axis_state);
        ESP_LOGI("MotorStatus", "标志位（flags）: 电机错误=%d, 编码器错误=%d, 控制器错误=%d, 系统错误=%d, 轨迹完成=%d",
                 (current_status.flags & 0x01) ? 1 : 0,
                 (current_status.flags & 0x02) ? 1 : 0,
                 (current_status.flags & 0x04) ? 1 : 0,
                 (current_status.flags & 0x08) ? 1 : 0,
                 (current_status.flags & 0x80) ? 1 : 0);
        ESP_LOGI("MotorStatus", "保留字段（reserved）: 0x%02X", current_status.reserved);
        ESP_LOGI("MotorStatus", "心跳计数（life）: %u", current_status.life);
        ESP_LOGI("MotorStatus", "位置估计值（pos_estimate）: %.2f rev", current_status.pos_estimate);
        ESP_LOGI("MotorStatus", "速度估计值（vel_estimate）: %.2f rev/s", current_status.vel_estimate);
        ESP_LOGI("MotorStatus", "电流设定值（iq_setpoint）: %.2f A", current_status.iq_setpoint);
        ESP_LOGI("MotorStatus", "电流测量值（iq_measured）: %.2f A", current_status.iq_measured);
        ESP_LOGI("MotorStatus", "通信状态（living）: %d", current_status.living);
        ESP_LOGI("MotorStatus", "--------------------------------------------------");
    } else {
        ESP_LOGE("MotorStatus", "获取电机状态失败，错误码: %s", esp_err_to_name(ret));
    }

    // 发送紧急停机指令
    ret = estop();
    if (ret == ESP_OK) {
        ESP_LOGI(EXAMPLE_TAG, "紧急停机成功");
    }

    // 等待2秒，观察停机状态
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 获取停机后的状态
    ret = get_current_motor_status(&current_status);
    if (ret == ESP_OK) {
        ESP_LOGI("MotorStatus", "--------------------- 电机状态 ---------------------");
        ESP_LOGI("MotorStatus", "错误码（axis_error）: 0x%08X", current_status.axis_error);
        ESP_LOGI("MotorStatus", "当前状态（axis_state）: %u", current_status.axis_state);
        ESP_LOGI("MotorStatus", "标志位（flags）: 电机错误=%d, 编码器错误=%d, 控制器错误=%dHome, 系统错误=%d, 轨迹完成=%d",
                 (current_status.flags & 0x01) ? 1 : 0,
                 (current_status.flags & 0x02) ? 1 : 0,
                 (current_status.flags & 0x04) ? 1 : 0,
                 (current_status.flags & 0x08) ? 1 : 0,
                 (current_status.flags & 0x80) ? 1 : 0);
        ESP_LOGI("MotorStatus", "保留字段（reserved）: 0x%02X", current_status.reserved);
        ESP_LOGI("MotorStatus", "心跳计数（life）: %u", current_status.life);
        ESP_LOGI("MotorStatus", "位置估计值（pos_estimate）: %.2f rev", current_status.pos_estimate);
        ESP_LOGI("MotorStatus", "速度估计值（vel_estimate）: %.2f rev/s", current_status.vel_estimate);
        ESP_LOGI("MotorStatus", "电流设定值（iq_setpoint）: %.2f A", current_status.iq_setpoint);
        ESP_LOGI("MotorStatus", "电流测量值（iq_measured）: %.2f A", current_status.iq_measured);
        ESP_LOGI("MotorStatus", "通信状态（living）: %d", current_status.living);
        ESP_LOGI("MotorStatus", "--------------------------------------------------");
    } else {
        ESP_LOGE("MotorStatus", "获取电机状态失败，错误码: %s", esp_err_to_name(ret));
    }

    // 清除所有错误
    ret = clear_errors();
    if (ret == ESP_OK) {
        ESP_LOGI(EXAMPLE_TAG, "错误清除成功");
    }

    // 等待1秒，观察错误清除效果
    vTaskDelay(pdMS_TO_TICKS(1000));

    // 获取错误清除后的状态
    ret = get_current_motor_status(&current_status);
    if (ret == ESP_OK) {
        ESP_LOGI("MotorStatus", "--------------------- 电机状态 ---------------------");
        ESP_LOGI("MotorStatus", "错误码（axis_error）: 0x%08X", current_status.axis_error);
        ESP_LOGI("MotorStatus", "当前状态（axis_state）: %u", current_status.axis_state);
        ESP_LOGI("MotorStatus", "标志位（flags）: 电机错误=%d, 编码器错误=%d, 控制器错误=%d, 系统错误=%d, 轨迹完成=%d",
                 (current_status.flags & 0x01) ? 1 : 0,
                 (current_status.flags & 0x02) ? 1 : 0,
                 (current_status.flags & 0x04) ? 1 : 0,
                 (current_status.flags & 0x08) ? 1 : 0,
                 (current_status.flags & 0x80) ? 1 : 0);
        ESP_LOGI("MotorStatus", "保留字段（reserved）: 0x%02X", current_status.reserved);
        ESP_LOGI("MotorStatus", "心跳计数（life）: %u", current_status.life);
        ESP_LOGI("MotorStatus", "位置估计值（pos_estimate）: %.2f rev", current_status.pos_estimate);
        ESP_LOGI("MotorStatus", "速度估计值（vel_estimate）: %.2f rev/s", current_status.vel_estimate);
        ESP_LOGI("MotorStatus", "电流设定值（iq_setpoint）: %.2f A", current_status.iq_setpoint);
        ESP_LOGI("MotorStatus", "电流测量值（iq_measured）: %.2f A", current_status.iq_measured);
        ESP_LOGI("MotorStatus", "通信状态（living）: %d", current_status.living);
        ESP_LOGI("MotorStatus", "--------------------------------------------------");
    } else {
        ESP_LOGE("MotorStatus", "获取电机状态失败，错误码: %s", esp_err_to_name(ret));
    }

    // 触发电机重启
    ret = reboot();
    if (ret == ESP_OK) {
        ESP_LOGI(EXAMPLE_TAG, "重启成功");
    }

    // 等待1秒，观察重启效果
    vTaskDelay(pdMS_TO_TICKS(1000));

    // 获取重启后的状态
    ret = get_current_motor_status(&current_status);
    if (ret == ESP_OK) {
        ESP_LOGI("MotorStatus", "--------------------- 电机状态 ---------------------");
        ESP_LOGI("MotorStatus", "错误码（axis_error）: 0x%08X", current_status.axis_error);
        ESP_LOGI("MotorStatus", "当前状态（axis_state）: %u", current_status.axis_state);
        ESP_LOGI("MotorStatus", "标志位（flags）: 电机错误=%d, 编码器错误=%d, 控制器错误=%d, 系统错误=%d, 轨迹完成=%d",
                 (current_status.flags & 0x01) ? 1 : 0,
                 (current_status.flags & 0x02) ? 1 : 0,
                 (current_status.flags & 0x04) ? 1 : 0,
                 (current_status.flags & 0x08) ? 1 : 0,
                 (current_status.flags & 0x80) ? 1 : 0);
        ESP_LOGI("MotorStatus", "保留字段（reserved）: 0x%02X", current_status.reserved);
        ESP_LOGI("MotorStatus", "心跳计数（life）: %u", current_status.life);
        ESP_LOGI("MotorStatus", "位置估计值（pos_estimate）: %.2f rev", current_status.pos_estimate);
        ESP_LOGI("MotorStatus", "速度估计值（vel_estimate）: %.2f rev/s", current_status.vel_estimate);
        ESP_LOGI("MotorStatus", "电流设定值（iq_setpoint）: %.2f A", current_status.iq_setpoint);
        ESP_LOGI("MotorStatus", "电流测量值（iq_measured）: %.2f A", current_status.iq_measured);
        ESP_LOGI("MotorStatus", "通信状态（living）: %d", current_status.living);
        ESP_LOGI("MotorStatus", "--------------------------------------------------");
    } else {
        ESP_LOGE("MotorStatus", "获取电机状态失败，错误码: %s", esp_err_to_name(ret));
    }

    vTaskDelete(NULL);  // 任务结束，自我删除
}

/**
 * @brief 主函数，初始化TWAI驱动并创建发送和接收任务
 * @details
 * - 初始化TWAI驱动，配置GPIO、时序和过滤器。
 * - 创建互斥锁以保护MotorStatus。
 * - 初始化MotorStatus实例并创建发送和接收任务。
 * @note
 * - 确保TX_GPIO_NUM和RX_GPIO_NUM在配置文件中正确设置。
 * - MotorStatus实例为局部变量，生命周期与任务绑定。
 */
void app_main(void) {
    // 安装TWAI驱动
    ESP_ERROR_CHECK(twai_driver_install(&g_config, &t_config, &f_config));
    ESP_LOGI(EXAMPLE_TAG, "TWAI驱动安装成功");

    // 启动TWAI驱动
    ESP_ERROR_CHECK(twai_start());
    ESP_LOGI(EXAMPLE_TAG, "TWAI驱动启动成功");

    // 创建互斥锁
    motor_status_mutex = xSemaphoreCreateMutex();
    if (motor_status_mutex == NULL) {
        ESP_LOGE(EXAMPLE_TAG, "互斥锁创建失败");
        return;
    }

    // 初始化MotorStatus实例
    MotorStatus status = {0};
    g_motor_status = &status;  // 绑定全局指针

    // 创建接收任务（优先级8）
    xTaskCreatePinnedToCore(twai_receive_task, "TWAI_rx", 4096, &status, 8, NULL, tskNO_AFFINITY);
    // 创建发送任务（优先级9)
    xTaskCreatePinnedToCore(twai_transmit_task, "TWAI_tx", 4096, NULL, 9, NULL, tskNO_AFFINITY);
}
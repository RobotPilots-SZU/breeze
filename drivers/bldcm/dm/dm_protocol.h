/*
 * Copyright (c) 2025 RobotPilots-SZU
 * SPDX-License-Identifier: Apache-2.0
 * author: Sassinak
 */

#ifndef DM_PROTOCOL_H
#define DM_PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <drivers/bldcm/bldcm_dm.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/can.h>


#ifdef CONFIG_CAN_RX_MANAGER
#include <drivers/can_rx_manager.h>
#endif
#ifdef CONFIG_CAN_TX_MANAGER
#include <drivers/can_tx_manager.h>
#endif

#define LOG_LEVEL CONFIG_BLDCM_LOG_LEVEL
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(motor_dm_can);


/* Fallbacks for static analysis (Zephyr builds define these via autoconf.h) */
#ifndef CONFIG_BLDCM_HEARTBEAT_OFFLINE_TIMEOUT_MS
#define CONFIG_BLDCM_HEARTBEAT_OFFLINE_TIMEOUT_MS 100
#endif
#ifndef CONFIG_BLDCM_HEARTBEAT_POLL_PERIOD_MS
#define CONFIG_BLDCM_HEARTBEAT_POLL_PERIOD_MS 10
#endif

#define DM43_MAX_CURRENT 10.25  // dm43最大相电流，单位A
#define DM60_MAX_CURRENT 20.5   // dm60最大相电流，单位A
#define DM80_MAX_CURRENT 41     // dm80最大相电流，单位A
#define DM100_MAX_CURRENT 100   // dm100最大相电流，单位A

typedef struct motor_dm_parameter_limits_t
{
    float velocity_max; // rad/s
    float velocity_min; // rad/s
    float torque_max; // N·m
    float torque_min; // N·m
    float position_max; // rad
    float position_min; // rad
    float kp_max;
    float kp_min;
    float kd_max;
    float kd_min;
} motor_dm_parameter_limits_t;

/*
 * motor-id: DTS string -> const char*
 * control-mode: DTS enum -> DT_ENUM_IDX
 */
typedef struct motor_dm_config_t {
    motor_config_t common;
    uint16_t tx_id;
    uint16_t rx_id;
    motor_dm_type_t motor_type;
    const char *motor_label;
    motor_dm_mode_t control_mode;
    const motor_dm_parameter_limits_t parameter_limits;           // 上位机设定的参数限幅，必须要和固件对应起来！！！
    const struct device *can_dev;
#if defined(CONFIG_CAN_RX_MANAGER)
    const struct device *rx_mgr;            // 可选：接收管理器
#endif
#if defined(CONFIG_CAN_TX_MANAGER)
    const struct device *tx_mgr;            // 可选：发送管理器
#endif
} motor_dm_config_t;


typedef struct motor_dm_data_t
{
    motor_data_t motor_data;
    motor_register_data_t register_data;
    uint16_t tx_freq;                        // 发送频率，单位Hz，0表示仅手动发送
    uint8_t multi_torque_offset;            // 预计算的多电机扭矩帧偏移
    struct k_spinlock lock;                 // 保护 motor_data 的自旋锁，防止接收更新和心跳检测冲突
    bool registered;
#if defined(CONFIG_CAN_RX_MANAGER)
    int rxmanager_slot_id;                  // CAN RX管理器 槽位ID
#endif

#if defined(CONFIG_BLDCM_HEARTBEAT_AUTOCHECK)
    const struct device *dev_self;          // 指向自身设备的指针，用于心跳自动检测
    struct k_work_delayable hb_work;        // 心跳自动检测的延时工作
#endif
} motor_dm_data_t;


typedef enum {
    DM_CMD_RW_REG_ID = 0x7FF,                  // 达妙读写寄存器的报文ID
    DM_CMD_R_REG = 0x33,                      // 读寄存器命令字
    DM_CMD_W_REG = 0x55,                      // 写寄存器命令字
    DM_CMD_STORE = 0xAA,                        // 存储命令字
} motor_dm_command_id_t;


static inline float uint_to_float(uint16_t x_uint, float xmin, float xmax, uint8_t bit)
{
    float span = xmax - xmin;
    float data_norm = (float)x_uint / ((1 << bit) - 1);
    float x_float = data_norm * span + xmin;
    return x_float;
}

static inline uint16_t float_to_uint(float x, float xmin, float xmax, uint8_t bit)
{
    if (x < xmin) {
        x = xmin;
    } else if (x > xmax) {
        x = xmax;
    }
    float span = xmax - xmin;
    float data_norm = (x - xmin) / span;
    uint16_t x_uint = (uint16_t)(data_norm * ((1 << bit) - 1));
    return x_uint;
}

/*---------------------------------------------------dm_receive_protocol----------------------------------------------------- */

static inline int motor_dm_receive_data(const motor_dm_config_t *config, motor_rx_data_t *rx,
                                    const struct can_frame *frame)
{
    if(rx == NULL || frame == NULL || config == NULL) {
        LOG_ERR("[dm_motor_err] Invalid arguments to motor_dm_revdata");
        return -EINVAL;
    }

    rx->specific_data.dm.error_state = (uint8_t)(frame->data[0] >> 4);
    rx->encoder = (uint16_t)((frame->data[1] << 8) | frame->data[2]);
    rx->speed = (int16_t)(frame->data[3] << 4 | frame->data[4] >> 4);
    rx->iq = (int16_t)(((frame->data[4] & 0x0F) << 8) | frame->data[5]);
    rx->valid_mask = (uint32_t)(MOTOR_RX_VALID_TORQUE_CURRENT |
                                                     MOTOR_RX_VALID_SPEED |
                                                     MOTOR_RX_VALID_ENCODER |
                                                     MOTOR_RX_TYPE_DM);
    rx->specific_data.dm.velocity =
        uint_to_float(rx->speed, config->parameter_limits.velocity_min, config->parameter_limits.velocity_max, 12);
    rx->specific_data.dm.position =
        uint_to_float(rx->encoder, config->parameter_limits.position_min, config->parameter_limits.position_max, 16);
    rx->specific_data.dm.torque =
        uint_to_float(rx->iq, config->parameter_limits.torque_min, config->parameter_limits.torque_max, 12);
    return 0;
}

/**
 * @brief 达妙电机读取寄存器返回数据的解析函数
 *
 * @param frame
 * @return motor_register_data_t*
 */
static inline bool motor_dm_readreg_back(motor_register_data_t *register_data, const struct can_frame *frame)
{
    if (register_data == NULL || frame == NULL) {
        LOG_ERR("[dm_motor_err] Invalid arguments to readreg back function");
        return false;
    }
    if(frame->data[2] != DM_CMD_R_REG)
    {
        LOG_ERR("[dm_motor_err] Received CAN frame is not a read register response");
        return false;
    }
    register_data->can_id = frame->data[0] | (frame->data[1] << 8);

    register_data->register_address = frame->data[3];
    register_data->data[0] = frame->data[4];
    register_data->data[1] = frame->data[5];
    register_data->data[2] = frame->data[6];
    register_data->data[3] = frame->data[7];
    return true;
}

/**
 * @brief 达妙电机写寄存器返回数据的解析函数
 *
 * @param frame
 * @return motor_register_data_t*
 */
static inline bool motor_dm_writereg_back(motor_register_data_t *register_data, const struct can_frame *frame)
{
    if (register_data == NULL || frame == NULL) {
        LOG_ERR("[dm_motor_err] Invalid arguments to writereg back function");
        return false;
    }
    if(frame->data[2] != DM_CMD_W_REG)
    {
        LOG_ERR("[dm_motor_err] Received CAN frame is not a write register response");
        return false;
    }
    register_data->can_id = frame->data[0] | (frame->data[1] << 8);

    register_data->register_address = frame->data[3];         // 注意这里返回的是寄存器设置的值，不是实际值
    register_data->data[0] = frame->data[4];
    register_data->data[1] = frame->data[5];
    register_data->data[2] = frame->data[6];
    register_data->data[3] = frame->data[7];
    return true;
}

/**
 * @brief 达妙电机存储寄存器返回数据的解析函数
 *
 * @param frame
 * @return void
 */
static inline void motor_dm_storereg_back(const struct can_frame *frame)
{
    if (frame == NULL) {
        LOG_ERR("[dm_motor_err] Invalid arguments to storereg back function");
        return;
    }
    uint16_t canID = frame->data[0] | (frame->data[1] << 8);
    if(frame->data[3] == 1 && frame->data[2] == DM_CMD_STORE)
    {
        LOG_INF("[dm_motor_info] Store register successfully, motor ID: 0x%04X", canID);
        return;
    }
    LOG_ERR("[dm_motor_err] Failed to store register, motor ID: 0x%04X", canID);
    return;
}

/*---------------------------------------------------dm_single_control_api----------------------------------------------------- */


static void motor_dm_one_shot_cb(const struct device *dev, int error, void *user_data)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(error);
    ARG_UNUSED(user_data);
}

/**
 * @brief 达妙电机读寄存器的数据
 *
 * @param dev
 * @param register_address 寄存器的地址
 * @return int
 */
static inline int motor_dm_read_register(const struct device *dev, uint8_t register_address)
{
    motor_dm_config_t *config = (motor_dm_config_t *)dev->config;
    if(config == NULL)
    {
        LOG_ERR("[dm_motor_err] Device config is NULL");
        return -EINVAL;
    }
    struct can_frame item = {0};
    item.flags = 0;
    item.dlc = 8;
    item.id = DM_CMD_RW_REG_ID;     // 达妙读写寄存器的报文ID
    item.data[0] = (config->tx_id) & 0xFF;             // can_id的低8位
    item.data[1] = ((config->tx_id) >> 8) & 0xFF;    // can_id的高8位
    item.data[2] = DM_CMD_R_REG;                          // 读取寄存器命令字
    item.data[3] = register_address;                      // 寄存器地址

    int ret = can_send(config->can_dev, &item, K_NO_WAIT, motor_dm_one_shot_cb, NULL);
    if (ret < 0) {
        LOG_ERR("[dm_motor_err] Failed to send read register command: %d", ret);
    }
    return ret;
}

/**
 * @brief 写入寄存器数据
 *
 * @param dev
 * @param register_address 寄存器地址
 * @param data 要写入的数据
 * @return int
 */
static inline int motor_dm_write_register(const struct device *dev, uint8_t register_address, uint32_t data)
{
    motor_dm_config_t *config = (motor_dm_config_t *)dev->config;
    if(config == NULL)
    {
        LOG_ERR("[dm_motor_err] Device config is NULL");
        return -EINVAL;
    }
    struct can_frame item = {0};
    item.flags = 0;
    item.dlc = 8;
    item.id = DM_CMD_RW_REG_ID;     // 达妙读写寄存器的报文ID
    item.data[0] = (config->tx_id) & 0xFF;             // can_id的低8位
    item.data[1] = ((config->tx_id) >> 8) & 0xFF;    // can_id的高8位
    item.data[2] = DM_CMD_W_REG;                          // 写寄存器命令字
    item.data[3] = register_address;                      // 寄存器地址
    item.data[4] = (data) & 0xFF;
    item.data[5] = (data >> 8) & 0xFF;
    item.data[6] = (data >> 16) & 0xFF;
    item.data[7] = (data >> 24) & 0xFF;
    int ret = can_send(config->can_dev, &item, K_NO_WAIT, motor_dm_one_shot_cb, NULL);
    if (ret < 0) {
        LOG_ERR("[dm_motor_err] Failed to send write register command: %d", ret);
    }
    return ret;
}

/**
 * @brief 存储寄存器数据到达妙电机的非易失性存储中
 *
 * @param dev
 * @param register_address
 * @return int
 */
static inline int motor_dm_store(const struct device *dev, uint8_t register_address)
{
    motor_dm_config_t *config = (motor_dm_config_t *)dev->config;
    if(config == NULL)
    {
        LOG_ERR("[dm_motor_err] Device is NULL");
        return -EINVAL;
    }
    struct can_frame item = {0};
    item.flags = 0;
    item.dlc = 4;
    item.id = DM_CMD_RW_REG_ID;     // 达妙存储寄存器的报文ID
    item.data[0] = (config->tx_id) & 0xFF;             // can_id的低8位
    item.data[1] = (config->tx_id >> 8) & 0xFF;    // can_id的高8位
    item.data[2] = DM_CMD_STORE;                          // 存储命令字
    item.data[3] = register_address;                      // 寄存器地址
    int ret = can_send(config->can_dev, &item, K_NO_WAIT, motor_dm_one_shot_cb, NULL);
    if (ret < 0) {
        LOG_ERR("[dm_motor_err] Failed to send store command: %d", ret);
    }
    return ret;
}


/**
 * @brief 达妙电机使能函数
 *
 * @param dev
 * @return int
 */
static inline int motor_dm_enable(const struct device *dev)
{
    motor_dm_data_t *data = (motor_dm_data_t *)dev->data;
    motor_dm_config_t *config = (motor_dm_config_t *)dev->config;
    if(data == NULL || config == NULL)
    {
        LOG_ERR("[dm_motor_err] Device data or config is NULL");
        return -EINVAL;
    }
    struct can_frame item = {0};
    item.id = config->tx_id;
    item.flags = 0;
    item.dlc = 8;
    item.data[0] = 0xFF;
    item.data[1] = 0xFF;
    item.data[2] = 0xFF;
    item.data[3] = 0xFF;
    item.data[4] = 0xFF;
    item.data[5] = 0xFF;
    item.data[6] = 0xFF;
    item.data[7] = 0xFC;     // 达妙电机使能命令
    int ret = can_send(config->can_dev, &item, K_NO_WAIT, motor_dm_one_shot_cb, NULL);
    if (ret < 0) {
        LOG_ERR("[dm_motor_err] Failed to send enable command: %d", ret);
    }
    return ret;
}

/**
 * @brief 达妙电机失能函数
 *
 * @param dev
 * @return int
 */
static inline int motor_dm_disable(const struct device *dev)
{
    motor_dm_data_t *data = (motor_dm_data_t *)dev->data;
    motor_dm_config_t *config = (motor_dm_config_t *)dev->config;
    if(data == NULL || config == NULL)
    {
        LOG_ERR("[dm_motor_err] Device data or config is NULL");
        return -EINVAL;
    }
    struct can_frame item = {0};
    item.id = config->tx_id;
    item.flags = 0;
    item.dlc = 8;
    item.data[0] = 0xFF;
    item.data[1] = 0xFF;
    item.data[2] = 0xFF;
    item.data[3] = 0xFF;
    item.data[4] = 0xFF;
    item.data[5] = 0xFF;
    item.data[6] = 0xFF;
    item.data[7] = 0xFD;     // 达妙电机失能命令
    int ret = can_send(config->can_dev, &item, K_NO_WAIT, motor_dm_one_shot_cb, NULL);
    if (ret < 0) {
        LOG_ERR("[dm_motor_err] Failed to send disable command: %d", ret);
    }
    return ret;
}

/**
 * @brief 达妙电机保存零点的函数
 *
 * @param dev
 * @return int
 */
static inline int motor_dm_save_zero_pos(const struct device *dev)
{
    motor_dm_config_t *config = (motor_dm_config_t *)dev->config;
    if(config == NULL)
    {
        LOG_ERR("[dm_motor_err] Device data or config is NULL");
        return -EINVAL;
    }
    struct can_frame item = {0};
    item.id = config->tx_id;
    item.flags = 0;
    item.dlc = 8;
    item.data[0] = 0xFF;
    item.data[1] = 0xFF;
    item.data[2] = 0xFF;
    item.data[3] = 0xFF;
    item.data[4] = 0xFF;
    item.data[5] = 0xFF;
    item.data[6] = 0xFF;
    item.data[7] = 0xFE;     // 达妙电机保存

    int ret = can_send(config->can_dev, &item, K_NO_WAIT, motor_dm_one_shot_cb, NULL);
    if (ret < 0) {
        LOG_ERR("[dm_motor_err] Failed to send save zero command: %d", ret);
    }
    return ret;
}

/**
 * @brief 达妙电机清楚错误的函数
 *
 * @param dev
 * @return int
 */
static inline int motor_dm_clear_error(const struct device *dev)
{
    motor_dm_config_t *config = (motor_dm_config_t *)dev->config;
    if(config == NULL)
    {
        LOG_ERR("[dm_motor_err] Device data or config is NULL");
        return -EINVAL;
    }
    struct can_frame item = {0};
    item.id = config->tx_id;
    item.flags = 0;
    item.dlc = 8;
    item.data[0] = 0xFF;
    item.data[1] = 0xFF;
    item.data[2] = 0xFF;
    item.data[3] = 0xFF;
    item.data[4] = 0xFF;
    item.data[5] = 0xFF;
    item.data[6] = 0xFF;
    item.data[7] = 0xFB;     // 达妙电机清除错误

    int ret = can_send(config->can_dev, &item, K_NO_WAIT, motor_dm_one_shot_cb, NULL);
    if (ret < 0) {
        LOG_ERR("[dm_motor_err] Failed to send clear error command: %d", ret);
    }
    return ret;
}


/**
 * @brief MIT控制模式。建议看达妙电机的相关文档，理解MIT控制模式的原理和参数含义后再使用这个函数进行控制。
 *
 * @param dev
 * @param pos
 * @param vel
 * @param position_kp
 * @param position_kd
 * @param torque
 * @return int
 */
static inline int motor_dm_encode_mit_command(const struct device *dev, float pos, float vel, float position_kp, float position_kd, float torque)
{
    motor_dm_config_t *config = (motor_dm_config_t *)dev->config;
    motor_dm_data_t *data = (motor_dm_data_t *)dev->data;
    if(config == NULL || data == NULL)
    {
        LOG_ERR("[dm_motor_err] Device config or data is NULL");
        return -EINVAL;
    }

    data->motor_data.tx_data[0] = (float_to_uint(pos, config->parameter_limits.position_min, config->parameter_limits.position_max, 16) >> 8) & 0xFF;
    data->motor_data.tx_data[1] = float_to_uint(pos, config->parameter_limits.position_min, config->parameter_limits.position_max, 16) & 0xFF;
    data->motor_data.tx_data[2] = (float_to_uint(vel, config->parameter_limits.velocity_min, config->parameter_limits.velocity_max, 12) >> 4) & 0xFF;
    data->motor_data.tx_data[3] = ((float_to_uint(vel, config->parameter_limits.velocity_min, config->parameter_limits.velocity_max, 12) & 0x0F) << 4)
                                | ((float_to_uint(position_kp, config->parameter_limits.kp_min, config->parameter_limits.kp_max, 12) >> 8) & 0x0F);
    data->motor_data.tx_data[4] = float_to_uint(position_kp, config->parameter_limits.kp_min, config->parameter_limits.kp_max, 12) & 0xFF;
    data->motor_data.tx_data[5] = (float_to_uint(position_kd, config->parameter_limits.kd_min, config->parameter_limits.kd_max, 12) >> 4) & 0xFF;
    data->motor_data.tx_data[6] = ((float_to_uint(position_kd, config->parameter_limits.kd_min, config->parameter_limits.kd_max, 12) & 0x0F) << 4)
                                | ((float_to_uint(torque, config->parameter_limits.torque_min, config->parameter_limits.torque_max, 12) >> 8) & 0x0F);
    data->motor_data.tx_data[7] = float_to_uint(torque, config->parameter_limits.torque_min, config->parameter_limits.torque_max, 12) & 0xFF;
    return 0;
}

/**
 * @brief 达妙电机位置速度控制函数
 *
 * @param dev
 * @param pos
 * @param vel 这个速度是梯形加速度运行下的最高速度，也就是匀速段的速度值。
 * @return int
 */
static inline int motor_dm_position_velocity_control(const struct device *dev, float pos, float vel)
{
    motor_dm_config_t *config = (motor_dm_config_t *)dev->config;
    motor_dm_data_t *data = (motor_dm_data_t *)dev->data;
    if(config == NULL || data == NULL)
    {
        LOG_ERR("[dm_motor_err] Device config or data is NULL");
        return -EINVAL;
    }

    uint8_t *pbuf,*vbuf;
    pbuf = (uint8_t *)&pos;
    vbuf = (uint8_t *)&vel;
    data->motor_data.tx_data[0] = *pbuf;
    data->motor_data.tx_data[1] = *(pbuf + 1);
    data->motor_data.tx_data[2] = *(pbuf + 2);
    data->motor_data.tx_data[3] = *(pbuf + 3);
    data->motor_data.tx_data[4] = *vbuf;
    data->motor_data.tx_data[5] = *(vbuf + 1);
    data->motor_data.tx_data[6] = *(vbuf + 2);
    data->motor_data.tx_data[7] = *(vbuf + 3);
    return 0;

}

/**
 * @brief 达妙电机速度控制模式，需要注意这个报文的dlc应该是4
 *
 * @param dev
 * @param vel
 * @return int
 */
static inline int motor_dm_velocity_control(const struct device *dev, float vel)
{
    motor_dm_config_t *config = (motor_dm_config_t *)dev->config;
    motor_dm_data_t *data = (motor_dm_data_t *)dev->data;
    if(config == NULL || data == NULL)
    {
        LOG_ERR("[dm_motor_err] Device config or data is NULL");
        return -EINVAL;
    }

    uint8_t *vbuf;
    vbuf = (uint8_t *)&vel;
    data->motor_data.tx_data[0] = *vbuf;
    data->motor_data.tx_data[1] = *(vbuf + 1);
    data->motor_data.tx_data[2] = *(vbuf + 2);
    data->motor_data.tx_data[3] = *(vbuf + 3);
    return 0;

}

#ifdef __cplusplus
}
#endif

#endif

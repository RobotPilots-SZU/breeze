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
#include <drivers/bldcm/bldcm.h>
#include <math.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/can.h>
#include <zephyr/sys/byteorder.h>
#include <string.h>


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

/** @brief 固件的线性量化端点，位置为 rad，速度为 rad/s，扭矩为 N·m。 */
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
/** @brief 达妙电机的设备树配置。量化端点必须与电机调试助手中的设置一致。 */
typedef struct motor_dm_config_t {
    motor_config_t common;
    uint16_t tx_id; ///< 完整控制帧 ID，为 CAN_ID、CAN_ID + 0x100 或 CAN_ID + 0x200。
    uint16_t rx_id; ///< 电机配置的 Master ID，用于过滤反馈帧。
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


/** @brief 达妙驱动的收发缓存、最近一次读寄存器回复和心跳状态。 */
typedef struct motor_dm_data_t
{
    motor_data_t motor_data;
    bool zero_requested; ///< 本机已提交设零命令，下一遥测开始新的采样段。
    motor_register_data_t register_data;
    uint16_t tx_freq;                        // 发送频率，单位Hz，0表示仅手动发送
    uint8_t multi_torque_offset;            // 预计算的多电机扭矩帧偏移
    struct k_spinlock lock;                 // 保护 motor_data 的自旋锁，防止接收更新和心跳检测冲突

#if defined(CONFIG_BLDCM_HEARTBEAT_AUTOCHECK)
    const struct device *dev_self;          // 指向自身设备的指针，用于心跳自动检测
    struct k_work_delayable hb_work;        // 心跳自动检测的延时工作
#endif
} motor_dm_data_t;

/** @brief 从单电机控制帧 ID 去掉模式偏移，取得电机配置的 CAN_ID。 */
static inline uint16_t motor_dm_node_id(const motor_dm_config_t *config)
{
    switch (config->control_mode) {
    case MOTOR_DM_MODE_POSITION_SPEED:
        return config->tx_id - 0x100U;
    case MOTOR_DM_MODE_SPEED:
        return config->tx_id - 0x200U;
    default:
        return config->tx_id;
    }
}

typedef enum {
    DM_CMD_RW_REG_ID = 0x7FF,                  // 达妙读写寄存器的报文ID
    DM_CMD_R_REG = 0x33,                      // 读寄存器命令字
    DM_CMD_W_REG = 0x55,                      // 写寄存器命令字
    DM_CMD_STORE = 0xAA,                        // 存储命令字
} motor_dm_command_id_t;


/** @brief 将无符号量化码映射回闭区间 [xmin, xmax]。 */
static inline float uint_to_float(uint16_t x_uint, float xmin, float xmax, uint8_t bit)
{
    float span = xmax - xmin;
    float data_norm = (float)x_uint / ((1 << bit) - 1);
    float x_float = data_norm * span + xmin;
    return x_float;
}

/** @brief 限幅后将物理量映射到 bit 位无符号码，向零截断。 */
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

/**
 * @brief 解码《调试助手使用说明书》V1.4 §4.1 的达妙反馈。
 * @param config 电机配置，包含与固件一致的量化端点。
 * @param[out] rx 保存 16/12/12 位位置、速度和扭矩原始码及物理值的快照。
 * @param frame 已校验的 8 字节 Master ID 数据帧。
 * @note data[0] 高四位为状态码，末两字节为 MOS 和电机线圈平均温度（°C）。
 *       通用原始字段 iq 在此保存扭矩码。
 */
static inline void motor_dm_receive_data(const motor_dm_config_t *config, motor_rx_data_t *rx,
                                    const struct can_frame *frame)
{
    rx->specific_data.dm.error_state = (uint8_t)(frame->data[0] >> 4);
    rx->specific_data.dm.mos_temp = frame->data[6];
    rx->specific_data.dm.motor_temp = frame->data[7];
    rx->encoder = (uint16_t)((frame->data[1] << 8) | frame->data[2]);
    rx->speed = (int16_t)(frame->data[3] << 4 | frame->data[4] >> 4);
    rx->iq = (int16_t)(((frame->data[4] & 0x0F) << 8) | frame->data[5]);
    rx->valid_mask = (uint32_t)(MOTOR_RX_VALID_TORQUE_CURRENT |
                                                     MOTOR_RX_VALID_SPEED |
                                                     MOTOR_RX_VALID_ENCODER |
                                                     MOTOR_RX_TYPE_DM);
    rx->specific_data.dm.velocity =
        uint_to_float(rx->speed, config->parameter_limits.velocity_min, config->parameter_limits.velocity_max, 12) *
        57.295779513F;
    rx->specific_data.dm.position =
        uint_to_float(rx->encoder, config->parameter_limits.position_min, config->parameter_limits.position_max, 16) *
        57.295779513F;
    rx->specific_data.dm.torque =
        uint_to_float(rx->iq, config->parameter_limits.torque_min, config->parameter_limits.torque_max, 12);
}

/**
 * @brief 提取寄存器读取回复中的节点 ID、寄存器地址和原始数据。
 * @param[out] register_data 最近一次读取回复的快照。
 * @param frame 8 字节读取回复，值保留为线上的小端字节序。
 */
static inline void motor_dm_readreg_back(motor_register_data_t *register_data, const struct can_frame *frame)
{
    register_data->can_id = frame->data[0] | (frame->data[1] << 8);

    register_data->register_address = frame->data[3];
    register_data->data[0] = frame->data[4];
    register_data->data[1] = frame->data[5];
    register_data->data[2] = frame->data[6];
    register_data->data[3] = frame->data[7];
}

/**
 * @brief 达妙电机存储寄存器返回数据的解析函数
 *
 * @param frame 寄存器存储回复。字节 3 为 1 时表示成功。
 */
static inline void motor_dm_storereg_back(const struct can_frame *frame)
{
    if (frame->data[3] != 1U) {
        /* The nonblocking store API cannot return the motor's rejection. */
        unsigned int can_id = frame->data[0] | (frame->data[1] << 8);
        LOG_WRN_RATELIMIT_RATE(1000, "DM register store rejected (CAN ID 0x%04X)", can_id);
    }
}

/*---------------------------------------------------dm_single_control_api----------------------------------------------------- */


static void motor_dm_one_shot_cb(const struct device *dev, int error, void *user_data)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(user_data);
    if (error != 0) {
        /* Completion errors cannot be returned by the nonblocking command API. */
        LOG_WRN_RATELIMIT_RATE(1000, "DM CAN command transmission failed: %d", error);
    }
}

extern const motor_driver_api_t motor_dm_can_api;

static inline const motor_dm_config_t *motor_dm_config(const struct device *dev)
{
    __ASSERT(dev != NULL && dev->api == &motor_dm_can_api, "Expected a DM motor device");
    return dev->config;
}

int motor_dm_read_register(const struct device *dev, uint8_t register_address)
{
    const motor_dm_config_t *config = motor_dm_config(dev);
    const uint16_t node_id = motor_dm_node_id(config);
    struct can_frame item = {0};
    item.flags = 0;
    item.dlc = 8;
    item.id = DM_CMD_RW_REG_ID;     // 达妙读写寄存器的报文ID
    sys_put_le16(node_id, item.data);
    item.data[2] = DM_CMD_R_REG;                          // 读取寄存器命令字
    item.data[3] = register_address;                      // 寄存器地址

    return can_send(config->can_dev, &item, K_NO_WAIT, motor_dm_one_shot_cb, NULL);
}

int motor_dm_write_register(const struct device *dev, uint8_t register_address, uint32_t data)
{
    const motor_dm_config_t *config = motor_dm_config(dev);
    struct can_frame item = {0};
    item.flags = 0;
    item.dlc = 8;
    item.id = DM_CMD_RW_REG_ID;     // 达妙读写寄存器的报文ID
    sys_put_le16(motor_dm_node_id(config), item.data);
    item.data[2] = DM_CMD_W_REG;                          // 写寄存器命令字
    item.data[3] = register_address;                      // 寄存器地址
    item.data[4] = (data) & 0xFF;
    item.data[5] = (data >> 8) & 0xFF;
    item.data[6] = (data >> 16) & 0xFF;
    item.data[7] = (data >> 24) & 0xFF;
    return can_send(config->can_dev, &item, K_NO_WAIT, motor_dm_one_shot_cb, NULL);
}

/**
 * @brief 存储寄存器数据到达妙电机的非易失性存储中
 *
 * @param dev 已初始化的达妙电机设备。
 * @param register_address 寄存器地址。
 * @return 成功提交为 0，提交失败为负错误码。
 */
int motor_dm_store(const struct device *dev, uint8_t register_address)
{
    const motor_dm_config_t *config = motor_dm_config(dev);
    struct can_frame item = {0};
    item.flags = 0;
    item.dlc = 4;
    item.id = DM_CMD_RW_REG_ID;     // 达妙存储寄存器的报文ID
    sys_put_le16(motor_dm_node_id(config), item.data);
    item.data[2] = DM_CMD_STORE;                          // 存储命令字
    item.data[3] = register_address;                      // 寄存器地址
    return can_send(config->can_dev, &item, K_NO_WAIT, motor_dm_one_shot_cb, NULL);
}


/**
 * @brief 提交使能命令，帧 ID 与当前控制模式相同，末字节为 0xFC。
 *
 * @param dev 已初始化的达妙电机设备。
 * @return 成功提交为 0，提交失败为负错误码。
 */
static inline int motor_dm_enable(const struct device *dev)
{
    const motor_dm_config_t *config = motor_dm_config(dev);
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
    return can_send(config->can_dev, &item, K_NO_WAIT, motor_dm_one_shot_cb, NULL);
}

/**
 * @brief 提交失能命令，帧 ID 与当前控制模式相同，末字节为 0xFD。
 *
 * @param dev 已初始化的达妙电机设备。
 * @return 成功提交为 0，提交失败为负错误码。
 */
static inline int motor_dm_disable(const struct device *dev)
{
    const motor_dm_config_t *config = motor_dm_config(dev);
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
    return can_send(config->can_dev, &item, K_NO_WAIT, motor_dm_one_shot_cb, NULL);
}

/**
 * @brief 提交保存当前位置为零点的命令，末字节为 0xFE。
 *
 * @param dev 已初始化的达妙电机设备。
 * @return 成功提交为 0，提交失败为负错误码。
 */
int motor_dm_save_zero_pos(const struct device *dev)
{
    const motor_dm_config_t *config = motor_dm_config(dev);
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
    if (ret == 0) {
        motor_dm_data_t *data = dev->data;
        k_spinlock_key_t key = k_spin_lock(&data->lock);
        data->zero_requested = true;
        data->motor_data.rx_data.valid_mask = 0;
        k_spin_unlock(&data->lock, key);
    }
    return ret;
}

/**
 * @brief 提交清除故障命令，帧 ID 与当前控制模式相同，末字节为 0xFB。
 *
 * @param dev 已初始化的达妙电机设备。
 * @return 成功提交为 0，提交失败为负错误码。
 */
static inline int motor_dm_clear_error(const struct device *dev)
{
    const motor_dm_config_t *config = motor_dm_config(dev);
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

    return can_send(config->can_dev, &item, K_NO_WAIT, motor_dm_one_shot_cb, NULL);
}


/**
 * @brief 缓存 MIT 模式的 8 字节控制帧，按固件端点限幅并量化为 16/12/12/12/12 位。
 *
 * @param dev 配置为 MIT 模式的达妙电机设备。
 * @param pos 电机侧位置给定，单位 degree。
 * @param vel 电机侧角速度给定，单位 degree/s。
 * @param position_kp 位置误差的比例增益，手册范围 0～500。
 * @param position_kd 速度误差的阻尼增益，手册范围 0～5。
 * @param torque 前馈扭矩给定，单位 N·m。
 */
void motor_dm_encode_mit_command(const struct device *dev, float pos, float vel,
                                 float position_kp, float position_kd, float torque)
{
    const motor_dm_config_t *config = motor_dm_config(dev);
    bool valid = config->control_mode == MOTOR_DM_MODE_MIT && isfinite(pos) && isfinite(vel) &&
                 isfinite(position_kp) && isfinite(position_kd) && isfinite(torque);
    __ASSERT(valid, "Invalid DM MIT command or control mode");
    if (!valid) {
        /* Preserve the last valid frame when assertions are disabled. */
        return;
    }
    motor_dm_data_t *data = (motor_dm_data_t *)dev->data;
    const float protocol_pos = pos * 0.01745329252F;
    const float protocol_vel = vel * 0.01745329252F;
    k_spinlock_key_t key = k_spin_lock(&data->lock);
    data->motor_data.tx_data[0] = (float_to_uint(protocol_pos, config->parameter_limits.position_min, config->parameter_limits.position_max, 16) >> 8) & 0xFF;
    data->motor_data.tx_data[1] = float_to_uint(protocol_pos, config->parameter_limits.position_min, config->parameter_limits.position_max, 16) & 0xFF;
    data->motor_data.tx_data[2] = (float_to_uint(protocol_vel, config->parameter_limits.velocity_min, config->parameter_limits.velocity_max, 12) >> 4) & 0xFF;
    data->motor_data.tx_data[3] = ((float_to_uint(protocol_vel, config->parameter_limits.velocity_min, config->parameter_limits.velocity_max, 12) & 0x0F) << 4)
                                | ((float_to_uint(position_kp, config->parameter_limits.kp_min, config->parameter_limits.kp_max, 12) >> 8) & 0x0F);
    data->motor_data.tx_data[4] = float_to_uint(position_kp, config->parameter_limits.kp_min, config->parameter_limits.kp_max, 12) & 0xFF;
    data->motor_data.tx_data[5] = (float_to_uint(position_kd, config->parameter_limits.kd_min, config->parameter_limits.kd_max, 12) >> 4) & 0xFF;
    data->motor_data.tx_data[6] = ((float_to_uint(position_kd, config->parameter_limits.kd_min, config->parameter_limits.kd_max, 12) & 0x0F) << 4)
                                | ((float_to_uint(torque, config->parameter_limits.torque_min, config->parameter_limits.torque_max, 12) >> 8) & 0x0F);
    data->motor_data.tx_data[7] = float_to_uint(torque, config->parameter_limits.torque_min, config->parameter_limits.torque_max, 12) & 0xFF;
    k_spin_unlock(&data->lock, key);
}

/**
 * @brief 缓存位置速度模式的 8 字节小端浮点控制帧。
 *
 * @param dev 配置为位置速度模式的达妙电机设备，发送 ID 为 CAN_ID + 0x100。
 * @param pos 电机侧目标位置，单位 degree。
 * @param vel 梯形速度曲线的匀速段速度上限，单位 degree/s。
 */
void motor_dm_position_velocity_control(const struct device *dev, float pos, float vel)
{
    bool valid = motor_dm_config(dev)->control_mode == MOTOR_DM_MODE_POSITION_SPEED &&
                 isfinite(pos) && isfinite(vel);
    __ASSERT(valid, "Invalid DM position-speed command or control mode");
    if (!valid) {
        /* Preserve the last valid frame when assertions are disabled. */
        return;
    }
    motor_dm_data_t *data = (motor_dm_data_t *)dev->data;

    const float protocol_pos = pos * 0.01745329252F;
    const float protocol_vel = vel * 0.01745329252F;
    uint32_t pos_bits, vel_bits;
    memcpy(&pos_bits, &protocol_pos, sizeof(pos_bits));
    memcpy(&vel_bits, &protocol_vel, sizeof(vel_bits));
    k_spinlock_key_t key = k_spin_lock(&data->lock);
    sys_put_le32(pos_bits, &data->motor_data.tx_data[0]);
    sys_put_le32(vel_bits, &data->motor_data.tx_data[4]);
    k_spin_unlock(&data->lock, key);
}

/**
 * @brief 缓存纯速度模式的 4 字节小端浮点控制帧。
 *
 * @param dev 配置为纯速度模式的达妙电机设备，发送 ID 为 CAN_ID + 0x200。
 * @param vel 电机侧角速度给定，单位 degree/s。
 */
void motor_dm_velocity_control(const struct device *dev, float vel)
{
    bool valid = motor_dm_config(dev)->control_mode == MOTOR_DM_MODE_SPEED && isfinite(vel);
    __ASSERT(valid, "Invalid DM speed command or control mode");
    if (!valid) {
        /* Preserve the last valid frame when assertions are disabled. */
        return;
    }
    motor_dm_data_t *data = (motor_dm_data_t *)dev->data;

    const float protocol_vel = vel * 0.01745329252F;
    uint32_t vel_bits;
    memcpy(&vel_bits, &protocol_vel, sizeof(vel_bits));
    k_spinlock_key_t key = k_spin_lock(&data->lock);
    sys_put_le32(vel_bits, data->motor_data.tx_data);
    k_spin_unlock(&data->lock, key);
}

#ifdef __cplusplus
}
#endif

#endif

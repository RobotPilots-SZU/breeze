/*
 * Copyright (c) 2025 RobotPilots-SZU
 * SPDX-License-Identifier: Apache-2.0
 * author: Sassinak
 */

#include "zephyr/syscalls/device.h"
#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT rp_dji_can_motor

#include "dji_protocol.h"
#include "angle_sample.h"
#include <drivers/bldcm/bldcm_dji.h>
#include <zephyr/sys/util.h>
#include <zephyr/sys/util_macro.h>
#include <errno.h>
#include <math.h>
#include <string.h>
#include <stddef.h>


static int motor_dji_update_heartbeat_status(const struct device *dev);

/** @brief 按最短跨圈差累计输出轴角度，要求相邻样本间转子位移不超过半圈。 */
static void motor_dji_update_angle(const motor_dji_config_t *config, motor_dji_data_t *data)
{
	const motor_rx_data_t *rx = &data->motor_data.rx_data;
	if (!motor_rx_has(rx, MOTOR_RX_VALID_ENCODER)) {
		return;
	}
	const uint16_t encoder = (uint16_t)rx->encoder;
	int32_t delta = (int32_t)encoder - (int32_t)data->last_encoder;
	const int32_t bound = config->common.encoder_cpr;
	if (delta > bound / 2) {
		delta -= bound;
	} else if (delta < -bound / 2) {
		delta += bound;
	}
	data->accumulated_angle += (float)delta * 360.0F /
						       ((float)bound * config->common.gear_ratio);
	data->last_encoder = encoder;
}

#if defined(CONFIG_BLDCM_HEARTBEAT_AUTOCHECK)
static void motor_dji_hb_work_handler(struct k_work *work)
{
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);           // 获取 k_work_delayable 指针
    motor_dji_data_t *data = CONTAINER_OF(dwork, motor_dji_data_t, hb_work);    // 获取 motor_dji_data_t 指针

    (void)motor_dji_update_heartbeat_status(data->dev_self);
    (void)k_work_schedule(&data->hb_work, K_MSEC(CONFIG_BLDCM_HEARTBEAT_POLL_PERIOD_MS));
}
#endif


#if defined(CONFIG_CAN_RX_MANAGER)
/**
 * @brief 校验反馈并更新角度和心跳，首次反馈或重连时重建编码器基准。
 * @param frame 接收管理器按反馈 ID 分发的 CAN 帧。
 * @param user_data 对应的 DJI 电机设备。
 */
static void motor_dji_can_rx_handler(const struct can_frame *frame, void *user_data)
{
    const struct device *motor_dev = (const struct device *)user_data;
    motor_dji_data_t *data = (motor_dji_data_t *)motor_dev->data;             // 获取 motor 数据结构体指针
    const motor_dji_config_t *config = (const motor_dji_config_t *)motor_dev->config;        // 获取 motor 配置结构体指针
    if ((frame->flags & (CAN_FRAME_RTR | CAN_FRAME_IDE | CAN_FRAME_FDF)) != 0U ||
        frame->dlc != 8U ||
        (((uint16_t)frame->data[0] << 8) | frame->data[1]) >= config->common.encoder_cpr) {
        return;
    }

    k_spinlock_key_t key = k_spin_lock(&data->lock);           // 加锁保护 motor_data
    uint64_t now = (uint64_t)k_uptime_get();
    data->motor_data.heartbeat_status.is_alive = true;

    /* 解析 CAN 帧数据 */
    switch (config->motor_type)
    {
        case MOTOR_DJI_TYPE_M3508:
        {
            motor_dji_m3508_parse_rx_frame(data, frame);
            break;
        }
        case MOTOR_DJI_TYPE_M2006:
        {
            motor_dji_m2006_parse_rx_frame(data, frame);
            break;
        }
        case MOTOR_DJI_TYPE_M6020:
        {
            motor_dji_m6020_parse_rx_frame(data, frame);
            break;
        }
        case MOTOR_DJI_TYPE_UNKNOWN:
        default:
        {
            __ASSERT(false, "Unsupported DJI motor type");
            break;
        }
    }
    if (motor_angle_sample_update(&data->motor_data.angle_sample, now, false)) {
        motor_dji_update_angle(config, data);
    } else {
        data->last_encoder = data->motor_data.rx_data.encoder;
    }

    data->motor_data.heartbeat_status.heartbeat_timestamp = now;
    k_spin_unlock(&data->lock, key);                           // 解锁
}
#endif


#if defined(CONFIG_CAN_TX_MANAGER)
/**
 * @brief 将大端电流给定填入共享控制帧的对应两字节槽位。
 * @param[in,out] frame 发送管理器正在组装的 8 字节控制帧。
 * @param user_data 对应的 DJI 电机设备。
 * @return 0。
 */
static int motor_dji_can_tx_fillbuffer_handler(struct can_frame *frame, void *user_data)
{
    const struct device *motor = (const struct device *)user_data; // 还原 motor 指针
    motor_dji_data_t *data = (motor_dji_data_t *)motor->data;
    const motor_dji_config_t *config = (const motor_dji_config_t *)motor->config;
    frame->dlc = 8;
    frame->flags = 0;
    const uint16_t rx_base = config->motor_type == MOTOR_DJI_TYPE_M6020 ? 0x204 : 0x200;
    const unsigned int idx = 2U * ((config->rx_id - rx_base - 1U) % 4U);
    k_spinlock_key_t key = k_spin_lock(&data->lock);
    memcpy(&frame->data[idx], &data->motor_data.tx_data[0], 2);
    k_spin_unlock(&data->lock, key);
    return 0;
}
#endif

/**
 * @brief 缓存电流给定，供发送管理器组帧。
 * @param dev DJI 电机设备。
 * @param bus_current 协议原始转矩电流给定值。
 * @return 0；调用者负责限制给定值范围。
 */
int motor_dji_set_current_raw(const struct device *dev, int16_t bus_current)
{
	const motor_dji_config_t *config = dev->config;
	if (config->control_mode != MOTOR_DJI_CONTROL_TORQUE) {
		return -ENOTSUP;
	}
    motor_dji_data_t *data = dev->data;
    k_spinlock_key_t key = k_spin_lock(&data->lock);
    data->motor_data.tx_data[0] = (uint8_t)((bus_current >> 8) & 0xFF);
    data->motor_data.tx_data[1] = (uint8_t)(bus_current & 0xFF);
    k_spin_unlock(&data->lock, key);
    return 0;
}

static const motor_config_t *motor_dji_get_config(const struct device *dev)
{
    const motor_dji_config_t *config = (const motor_dji_config_t *)dev->config;
    return &config->common;
}

static uint32_t motor_dji_get_capabilities(const struct device *dev)
{
	const motor_dji_config_t *config = dev->config;
	return config->control_mode == MOTOR_DJI_CONTROL_TORQUE ? MOTOR_CAP_TORQUE : 0U;
}

/** @brief 用驱动的线性模型将输出轴扭矩（N·m）换算为协议电流给定。 */
static float motor_dji_torque_to_current(const motor_dji_config_t *config, float torque)
{
    switch (config->motor_type) {
    case MOTOR_DJI_TYPE_M3508:
        return (torque / (0.02f * (float)config->common.gear_ratio)) *
               (16384.0f / 20.0f);
    case MOTOR_DJI_TYPE_M2006:
        return (torque / (0.18f * (float)config->common.gear_ratio)) *
               (10000.0f / 10.0f);
    case MOTOR_DJI_TYPE_M6020:
        return (torque / (0.741f * (float)config->common.gear_ratio)) *
               (16384.0f / 3.0f);
    default:
        __ASSERT(false, "Unsupported DJI motor type");
        return 0.0f;
    }
}

/** @brief 用线性模型估算输出轴扭矩（N·m）。C610 反馈字段比例未见于手册。 */
static float motor_dji_current_to_torque(const motor_dji_config_t *config, int16_t bus_current)
{
	switch (config->motor_type) {
	case MOTOR_DJI_TYPE_M3508: return (float)bus_current / (16384.0f / 20.0f) * 0.02f * config->common.gear_ratio;
	case MOTOR_DJI_TYPE_M2006: return (float)bus_current / (10000.0f / 10.0f) * 0.18f * config->common.gear_ratio;
	case MOTOR_DJI_TYPE_M6020: return (float)bus_current / (16384.0f / 3.0f) * 0.741f * config->common.gear_ratio;
	default: __ASSERT(false, "Unsupported DJI motor type"); return 0.0f;
	}
}

/** @brief 返回各电调在电流控制模式下规定的给定幅值上限。 */
static inline float motor_dji_current_limit(const motor_dji_config_t* config)
{
	switch (config->motor_type){
	case MOTOR_DJI_TYPE_M2006:
		return 10000.0F;
	case MOTOR_DJI_TYPE_M3508:
	case MOTOR_DJI_TYPE_M6020:
		return 16384.0F;
	default: __ASSERT(false, "Unsupported DJI motor type");
	}	
}

/** @brief 限幅并缓存输出轴扭矩（N·m）对应的电流给定。 */
static int motor_dji_set_torque(const struct device *dev, float torque)
{
    const motor_dji_config_t *config = (const motor_dji_config_t *)dev->config;
	if (config->control_mode != MOTOR_DJI_CONTROL_TORQUE) {
		return -ENOTSUP;
	}

    __ASSERT(isfinite(torque), "Infinite torque");

	float bus_current = motor_dji_torque_to_current(config, torque);
    const float current_limit = motor_dji_current_limit(config);
    bus_current = CLAMP(bus_current, -current_limit, current_limit);
    return motor_dji_set_current_raw(dev, (int16_t)lroundf(bus_current));
}


/**
 * @brief 检查反馈超时，离线时使反馈缓存失效。
 * @param dev DJI 电机设备。
 * @return 在线为 1，离线为 0。
 */
static int motor_dji_update_heartbeat_status(const struct device *dev)
{
    motor_dji_data_t *data = dev->data;
    k_spinlock_key_t key = k_spin_lock(&data->lock);
    uint64_t current_tick = (uint64_t)k_uptime_get();
    uint64_t last_tick = data->motor_data.heartbeat_status.heartbeat_timestamp;
    bool prev_alive = data->motor_data.heartbeat_status.is_alive;

    uint64_t elapsed = current_tick - last_tick;

    /* 超时后清除过期数据，等待下一帧重新建立编码器基准。 */
    if (prev_alive && elapsed > (uint64_t)CONFIG_BLDCM_HEARTBEAT_OFFLINE_TIMEOUT_MS) {
        data->motor_data.heartbeat_status.is_alive = false;
        memset(&data->motor_data.rx_data, 0, sizeof(data->motor_data.rx_data));
    }
    bool alive = data->motor_data.heartbeat_status.is_alive;
    k_spin_unlock(&data->lock, key);
    return alive ? 1 : 0;
}

/**
 * @brief 按反馈 ID 注册 RX 过滤器，并注册共享控制帧的 TX 回调。
 * @param dev DJI 电机设备。
 * @return 成功为 0，失败为负错误码。
 */
static int motor_dji_can_register_motor(const struct device *dev)
{
    const motor_dji_config_t *config = dev->config;
    motor_dji_data_t *data = dev->data;

#if defined(CONFIG_CAN_RX_MANAGER)
    struct can_filter filter = {
        .id = config->rx_id,
        .mask = CAN_STD_ID_MASK,
        .flags = 0,
    };
    int rx_ret = can_rx_manager_register(config->rx_mgr, &filter, motor_dji_can_rx_handler, (void *)dev);
    if (rx_ret < 0) {
        return rx_ret;
    }
#endif


#if defined(CONFIG_CAN_TX_MANAGER)
    int tx_ret = can_tx_manager_register(config->tx_mgr, config->tx_id, config->rx_id, 8, 0, data->tx_freq,
                                        motor_dji_can_tx_fillbuffer_handler, (void *)dev);
    if (tx_ret < 0) {
#if defined(CONFIG_CAN_RX_MANAGER)
        int rollback_ret = can_rx_manager_unregister(config->rx_mgr, rx_ret);
        if (rollback_ret < 0) {
            LOG_ERR("RX registration rollback failed: %d", rollback_ret);
        }
#endif
        return tx_ret;
    }
#endif
    ARG_UNUSED(config);
    ARG_UNUSED(data);
    return 0;
}

/** @brief 在锁内复制原始反馈快照到调用者提供的缓冲区。 */
static int motor_dji_can_get_rxdata(const struct device *dev, motor_rx_data_t *rx)
{
    motor_dji_data_t *data = dev->data;
    k_spinlock_key_t key = k_spin_lock(&data->lock);
    *rx = data->motor_data.rx_data;
    k_spin_unlock(&data->lock, key);
    return 0;
}


/**
 * @brief 获取电机心跳状态接口，供应用层/中间件调用
 *
 * @param dev DJI 电机设备。
 * @return 在线为 1，离线为 0。
 */
static int motor_dji_can_get_heartbeat_status(const struct device *dev)
{
    return motor_dji_update_heartbeat_status(dev);
}

/** @brief 报告输出轴角度（degree）、角速度（degree/s）、估算扭矩（N·m）和有效的温度（°C）。 */
static void motor_dji_get_report(const struct device *dev, motor_report_t *report)
{
    motor_dji_data_t *data = (motor_dji_data_t *)dev->data;
    const motor_dji_config_t *config = (const motor_dji_config_t *)dev->config;
    memset(report, 0, sizeof(*report));
    if (motor_dji_can_get_heartbeat_status(dev) <= 0) {
        return;
    }
    k_spinlock_key_t key = k_spin_lock(&data->lock);
    const motor_rx_data_t rx_snapshot = data->motor_data.rx_data;
    report->angle = data->accumulated_angle;
    report->angle_sample = data->motor_data.angle_sample;
    k_spin_unlock(&data->lock, key);
    const motor_rx_data_t *rx = &rx_snapshot;
    if (motor_rx_has(rx, MOTOR_RX_VALID_ENCODER)) {
        report->native_angle = rx->encoder * config->common.encoder_period_deg / config->common.encoder_cpr;
        report->valid_mask |= MOTOR_REPORT_VALID_ANGLE;
    }
    if (motor_rx_has(rx, MOTOR_RX_VALID_SPEED)) {
		report->speed = (float)rx->speed * 6.0F / config->common.gear_ratio;
        report->valid_mask |= MOTOR_REPORT_VALID_SPEED;
    }
    if (motor_rx_has(rx, MOTOR_RX_VALID_TORQUE_CURRENT)) {
        report->torque = motor_dji_current_to_torque(config, rx->iq);
        report->valid_mask |= MOTOR_REPORT_VALID_TORQUE;
    }
    if (motor_rx_has(rx, MOTOR_RX_TYPE_DJI_3508)) {
        report->temp = rx->specific_data.m3508.temp;
        report->valid_mask |= MOTOR_REPORT_VALID_TEMPERATURE;
    } else if (motor_rx_has(rx, MOTOR_RX_TYPE_DJI_6020)) {
        report->temp = rx->specific_data.m6020.temp;
        report->valid_mask |= MOTOR_REPORT_VALID_TEMPERATURE;
    }
}

static void motor_dji_get_status(const struct device *dev, motor_status_t *status)
{
	status->online = motor_dji_can_get_heartbeat_status(dev) > 0;
}

static const motor_driver_api_t motor_dji_can_api = {
    .is_online = motor_dji_can_get_heartbeat_status,
    .get_rx_data = motor_dji_can_get_rxdata,
    .clear_error = NULL,
    .disable = NULL,
    .enable = NULL,
    .stop   = NULL,
    .get_config = motor_dji_get_config,
    .get_capabilities = motor_dji_get_capabilities,
    .set_torque = motor_dji_set_torque,
    .set_speed = NULL,
    .set_position = NULL,
    .get_report = motor_dji_get_report,
    .get_status = motor_dji_get_status,
};

/**
 * @brief 校验电流模式的收发 ID，启动 CAN 并注册收发回调。
 * @param dev DJI 电机设备。
 * @return 成功为 0，失败为负错误码。
 */
static int motor_dji_can_init(const struct device *dev)
{
    const motor_dji_config_t *config = dev->config;
    motor_dji_data_t *data = dev->data;

    __ASSERT(device_is_ready(config->can_dev), "CAN device not ready");
    __ASSERT(config->common.encoder_cpr > 0 && config->common.gear_ratio > 0,
             "Invalid encoder CPR or gear ratio");
    const bool gm6020 = config->motor_type == MOTOR_DJI_TYPE_M6020;
    const uint16_t first_rx = gm6020 ? 0x205 : 0x201;
    const uint16_t last_rx = gm6020 ? 0x20B : 0x208;
    const uint16_t expected_tx = config->rx_id < first_rx + 4U
        ? (gm6020 ? 0x1FE : 0x200) : (gm6020 ? 0x2FE : 0x1FF);
    if (config->rx_id < first_rx || config->rx_id > last_rx || config->tx_id != expected_tx) {
        return -EINVAL;
    }

	// 电机初始化失败在场上是可能出现的异常情况, 必须让应用层处理, 不应该断言跑死.

    int start_ret = can_start(config->can_dev);
    if ((start_ret < 0) && (start_ret != -EALREADY))
    {
        LOG_ERR("Failed to start CAN device, error: %d", start_ret);
        return start_ret;
    }

#if defined(CONFIG_CAN_RX_MANAGER)
    __ASSERT(device_is_ready(config->rx_mgr), "RX manager not ready");
#endif
#if defined(CONFIG_CAN_TX_MANAGER)
    __ASSERT(device_is_ready(config->tx_mgr), "TX manager not ready");
#endif

    memset(&data->motor_data, 0, sizeof(data->motor_data));
    data->last_encoder = 0;
    data->accumulated_angle = 0.0f;

    int ret = motor_dji_can_register_motor(dev);
    if (ret < 0) {
        return ret;
    }

#if defined(CONFIG_BLDCM_HEARTBEAT_AUTOCHECK)
    data->dev_self = dev;
    k_work_init_delayable(&data->hb_work, motor_dji_hb_work_handler);
    (void)k_work_schedule(&data->hb_work, K_MSEC(CONFIG_BLDCM_HEARTBEAT_POLL_PERIOD_MS));
#endif

    return 0;
}


/* ---------- Devicetree helpers ---------- */

#define MOTOR_DJI_CONTROL_MODE(inst) \
    DT_INST_ENUM_IDX(inst, control_mode)

#define MOTOR_DJI_TYPE(inst) \
    DT_INST_ENUM_IDX(inst, motor_type)

#define MOTOR_DJI_TORQUE_MAX(inst) \
    ((MOTOR_DJI_TYPE(inst) == MOTOR_DJI_TYPE_M3508) ? 0.4f : \
     ((MOTOR_DJI_TYPE(inst) == MOTOR_DJI_TYPE_M2006) ? 1.8f : \
      ((MOTOR_DJI_TYPE(inst) == MOTOR_DJI_TYPE_M6020) ? 2.223f : 0.0f)))

#define MOTOR_DJI_DEFINE(inst) \
    IF_ENABLED(CONFIG_CAN_RX_MANAGER, (BUILD_ASSERT(CONFIG_BLDCM_INIT_PRIORITY > CONFIG_CAN_RX_MANAGER_INIT_PRIORITY, "RX manager must initialize first");)) \
    IF_ENABLED(CONFIG_CAN_TX_MANAGER, (BUILD_ASSERT(CONFIG_BLDCM_INIT_PRIORITY > CONFIG_CAN_TX_MANAGER_INIT_PRIORITY, "TX manager must initialize first");)) \
    BUILD_ASSERT(DT_INST_PROP(inst, encoder_cpr) > 0 && DT_INST_PROP(inst, encoder_cpr) <= UINT16_MAX, "Invalid encoder CPR"); \
    MOTOR_DT_GEAR_RATIO_ASSERT(inst); \
    BUILD_ASSERT(DT_INST_PROP(inst, rx_id) >= 0 && DT_INST_PROP(inst, rx_id) <= CAN_STD_ID_MASK, "Invalid RX ID"); \
    BUILD_ASSERT(DT_INST_PROP(inst, tx_id) >= 0 && DT_INST_PROP(inst, tx_id) <= CAN_STD_ID_MASK, "Invalid TX ID"); \
    BUILD_ASSERT(DT_INST_PROP(inst, tx_freq) >= 0 && DT_INST_PROP(inst, tx_freq) <= UINT16_MAX, "Invalid TX frequency"); \
    static const motor_dji_config_t motor_dji_cfg_##inst = { \
        .common = { \
            .encoder_cpr = (uint16_t)DT_INST_PROP(inst, encoder_cpr), \
            .gear_ratio = MOTOR_DT_GEAR_RATIO(inst), \
            .angle_reference = MOTOR_ANGLE_FROM_FIRST_SAMPLE, \
            .encoder_period_deg = 360.0F / MOTOR_DT_GEAR_RATIO(inst), \
			.speed_min = (float)INT16_MIN * 6.0F / MOTOR_DT_GEAR_RATIO(inst), \
			.speed_max = (float)INT16_MAX * 6.0F / MOTOR_DT_GEAR_RATIO(inst), \
            .torque_min = -MOTOR_DJI_TORQUE_MAX(inst) * MOTOR_DT_GEAR_RATIO(inst), \
            .torque_max = MOTOR_DJI_TORQUE_MAX(inst) * MOTOR_DT_GEAR_RATIO(inst), \
        }, \
        .tx_id = (uint16_t)DT_INST_PROP(inst, tx_id), \
        .rx_id = (uint16_t)DT_INST_PROP(inst, rx_id), \
        .motor_label = DT_INST_PROP(inst, label), \
        .motor_type = (motor_dji_type_t)MOTOR_DJI_TYPE(inst), \
        .control_mode = (motor_dji_control_mode_t)MOTOR_DJI_CONTROL_MODE(inst), \
        .can_dev = DEVICE_DT_GET(DT_INST_PHANDLE(inst, can_bus)), \
        IF_ENABLED(CONFIG_CAN_RX_MANAGER, ( \
            .rx_mgr = DEVICE_DT_GET(DT_INST_PHANDLE(inst, rx_manager)), \
        )) \
        IF_ENABLED(CONFIG_CAN_TX_MANAGER, ( \
            .tx_mgr = DEVICE_DT_GET(DT_INST_PHANDLE(inst, tx_manager)), \
        )) \
    }; \
    static motor_dji_data_t motor_dji_data_##inst = {  \
        .tx_freq = (uint16_t)DT_INST_PROP(inst, tx_freq), \
    };  \
    DEVICE_DT_INST_DEFINE(inst, motor_dji_can_init, NULL, &motor_dji_data_##inst, \
                      &motor_dji_cfg_##inst, POST_KERNEL, CONFIG_BLDCM_INIT_PRIORITY, \
                  &motor_dji_can_api);

#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)
DT_INST_FOREACH_STATUS_OKAY(MOTOR_DJI_DEFINE)
#endif

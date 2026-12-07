/*
 * Copyright (c) 2025 RobotPilots-SZU
 * SPDX-License-Identifier: Apache-2.0
 * author: Sassinak
 */

#include "zephyr/syscalls/device.h"
#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT rp_dji_can_motor

#include "dji_protocol.h"
#include <zephyr/sys/util.h>
#include <zephyr/sys/util_macro.h>
#include <errno.h>
#include <string.h>
#include <stddef.h>


static int motor_dji_update_heartbeat_status(const struct device *dev);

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


/**
 * @brief CAN 接收回调函数，在注册电机之后将会自动开始接收对应 ID 的 CAN 帧
 *
 * @param frame
 * @param user_data
 */
#if defined(CONFIG_CAN_RX_MANAGER)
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

    const bool had_encoder = motor_rx_has(&data->motor_data.rx_data, MOTOR_RX_VALID_ENCODER)
		&& now - data->motor_data.heartbeat_status.heartbeat_timestamp <= CONFIG_BLDCM_HEARTBEAT_OFFLINE_TIMEOUT_MS;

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
    if (had_encoder) {
        motor_dji_update_angle(config, data);
    } else {
        data->last_encoder = data->motor_data.rx_data.encoder;
    }

    data->motor_data.heartbeat_status.heartbeat_timestamp = now;
    k_spin_unlock(&data->lock, key);                           // 解锁
}
#endif


/**
 * @brief
 * @param frame
 * @param user_data
 * @return int
 */
#if defined(CONFIG_CAN_TX_MANAGER)
static int motor_dji_can_tx_fillbuffer_handler(struct can_frame *frame, void *user_data)
{
    const struct device *motor = (const struct device *)user_data; // 还原 motor 指针
    motor_dji_data_t *data = (motor_dji_data_t *)motor->data;
    const motor_dji_config_t *config = (const motor_dji_config_t *)motor->config;
    frame->dlc = 8;
    frame->flags = 0;
    int idx = 2 * (((config->rx_id & 0x0f) - 1) % 4);
    k_spinlock_key_t key = k_spin_lock(&data->lock);
    memcpy(&frame->data[idx], &data->motor_data.tx_data[0], 2);
    k_spin_unlock(&data->lock, key);
    return 0;
}
#endif

/**
 * @brief 暴露给上层的电机控制接口函数，负责将 bus_current 值序列化到 Tx_data 里，电机发送报文的协议就在这里体现了。
 *
 * @param dev
 * @param bus_current
 * @return int
 */
static int motor_dji_can_control(const struct device *dev, int16_t bus_current)
{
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
    ARG_UNUSED(dev);
    return MOTOR_CAP_TORQUE;
}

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

static float motor_dji_current_to_torque(const motor_dji_config_t *config, int16_t bus_current)
{
	switch (config->motor_type) {
	case MOTOR_DJI_TYPE_M3508: return (float)bus_current / (16384.0f / 20.0f) * 0.02f * config->common.gear_ratio;
	case MOTOR_DJI_TYPE_M2006: return (float)bus_current / (10000.0f / 10.0f) * 0.18f * config->common.gear_ratio;
	case MOTOR_DJI_TYPE_M6020: return (float)bus_current / (16384.0f / 3.0f) * 0.741f * config->common.gear_ratio;
	default: __ASSERT(false, "Unsupported DJI motor type"); return 0.0f;
	}
}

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

static int motor_dji_set_torque(const struct device *dev, float torque)
{
    const motor_dji_config_t *config = (const motor_dji_config_t *)dev->config;

    __ASSERT(isfinite(torque), "Infinite torque");

	float bus_current = motor_dji_torque_to_current(config, torque);
    const float current_limit = motor_dji_current_limit(config);
    bus_current = CLAMP(bus_current, -current_limit, current_limit);
    return motor_dji_can_control(dev, (int16_t)lroundf(bus_current));
}


/**
 * @brief dji motor 心跳状态更新函数，供应用层/中间件调用以获取最新心跳状态.
 *        这个函数既可以在应用层创建线程调用，也可以启动自动检测（CONFIG_MOTOR_DJI_HEARTBEAT_AUTOCHECK）
 *
 * @param dev
 * @return int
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
 * @brief 单电机注册接口，通过 motor_id 识别电机实例，配置了can的接收过滤器
 *
 * @param dev
 * @return int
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
 * @param dev
 * @return int 1: alive, 0: not alive, <0: error code
 */
static int motor_dji_can_get_heartbeat_status(const struct device *dev)
{
    return motor_dji_update_heartbeat_status(dev);
}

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
    k_spin_unlock(&data->lock, key);
    const motor_rx_data_t *rx = &rx_snapshot;
    if (motor_rx_has(rx, MOTOR_RX_VALID_ENCODER)) {
        report->valid_mask |= MOTOR_REPORT_VALID_ANGLE;
    }
    if (motor_rx_has(rx, MOTOR_RX_VALID_SPEED)) {
        report->speed = (float)rx->speed / config->common.gear_ratio;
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
    .set_torque_current = motor_dji_can_control,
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
 * @brief dji电机实例的初始化
 *
 * @param dev
 * @return int
 */
static int motor_dji_can_init(const struct device *dev)
{
    const motor_dji_config_t *config = dev->config;
    motor_dji_data_t *data = dev->data;

    __ASSERT(device_is_ready(config->can_dev), "CAN device not ready");
    __ASSERT(config->common.encoder_cpr > 0 && config->common.gear_ratio > 0,
             "Invalid encoder CPR or gear ratio");
    __ASSERT(config->rx_id <= CAN_STD_ID_MASK && config->tx_id <= CAN_STD_ID_MASK &&
             (config->rx_id & 0x0f) >= 1 && (config->rx_id & 0x0f) <= 8,
             "Invalid CAN ID");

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
    BUILD_ASSERT(DT_INST_PROP(inst, gear_ratio) > 0 && DT_INST_PROP(inst, gear_ratio) <= UINT8_MAX, "Invalid gear ratio"); \
    BUILD_ASSERT(DT_INST_PROP(inst, rx_id) >= 0 && DT_INST_PROP(inst, rx_id) <= CAN_STD_ID_MASK, "Invalid RX ID"); \
    BUILD_ASSERT(DT_INST_PROP(inst, tx_id) >= 0 && DT_INST_PROP(inst, tx_id) <= CAN_STD_ID_MASK, "Invalid TX ID"); \
    BUILD_ASSERT(DT_INST_PROP(inst, tx_freq) >= 0 && DT_INST_PROP(inst, tx_freq) <= UINT16_MAX, "Invalid TX frequency"); \
    static const motor_dji_config_t motor_dji_cfg_##inst = { \
        .common = { \
            .encoder_cpr = (uint16_t)DT_INST_PROP(inst, encoder_cpr), \
            .gear_ratio = (uint8_t)DT_INST_PROP(inst, gear_ratio), \
            .speed_min = (float)INT16_MIN / DT_INST_PROP(inst, gear_ratio), \
            .speed_max = (float)INT16_MAX / DT_INST_PROP(inst, gear_ratio), \
            .torque_min = -MOTOR_DJI_TORQUE_MAX(inst) * (float)DT_INST_PROP(inst, gear_ratio), \
            .torque_max = MOTOR_DJI_TORQUE_MAX(inst) * (float)DT_INST_PROP(inst, gear_ratio), \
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

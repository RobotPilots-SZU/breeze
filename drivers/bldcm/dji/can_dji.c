/*
 * Copyright (c) 2025 RobotPilots-SZU
 * SPDX-License-Identifier: Apache-2.0
 * author: Sassinak
 */

#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT rp_dji_can_motor

#include "dji_protocol.h"
#include <zephyr/sys/util.h>
#include <zephyr/sys/util_macro.h>
#include <errno.h>
#include <string.h>
#include <stddef.h>


int motor_dji_update_heartbeat_status(const struct device *dev);

static void motor_dji_update_angle(const motor_dji_config_t *config, motor_dji_data_t *data)
{
	const motor_rx_data_t *rx = &data->motor_data.rx_data;
	if (!motor_rx_has(rx, MOTOR_RX_VALID_ENCODER) || config->common.encoder_cpr == 0U ||
	    config->common.gear_ratio == 0U) {
		return;
	}
	const uint16_t encoder = (uint16_t)rx->encoder;
	int32_t delta = (int32_t)encoder - (int32_t)data->last_encoder;
	const int32_t bound = config->common.encoder_cpr;
	if (!data->encoder_initialized) {
		data->last_encoder = encoder;
		data->encoder_initialized = true;
		return;
	}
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

    if (data->dev_self != NULL) {
        (void)motor_dji_update_heartbeat_status(data->dev_self);
        (void)k_work_schedule(&data->hb_work, K_MSEC(CONFIG_BLDCM_HEARTBEAT_POLL_PERIOD_MS));   // 重新调度下一次心跳检测
    }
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
    if ((motor_dev == NULL) || (frame == NULL))
    {
        LOG_ERR("[dji_motor_err] rx handle Invalid arguments");
        return;
    }
    motor_dji_data_t *data = (motor_dji_data_t *)motor_dev->data;             // 获取 motor 数据结构体指针
    const motor_dji_config_t *config = (const motor_dji_config_t *)motor_dev->config;        // 获取 motor 配置结构体指针
    if (config == NULL || data == NULL)
    {
        LOG_ERR("[dji_motor_err] data and config struct is NULL");
        return;
    }

    /* manager 已默认跳过 RTR，这里再做一次保护 */
    if ((frame->flags & CAN_FRAME_RTR) != 0U) {
        LOG_ERR("[dji_motor_err] RTR frame received");
        return;
    }

    k_spinlock_key_t key = k_spin_lock(&data->lock);           // 加锁保护 motor_data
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
            memset(&data->motor_data.rx_data, 0, sizeof(data->motor_data.rx_data));
            LOG_ERR("[dji_motor_err] rx handle unknown motor type: %d", config->motor_type);
            break;
        }
    }
    motor_dji_update_angle(config, data);
    data->motor_data.heartbeat_status.heartbeat_timestamp = (uint64_t)k_uptime_get();       // 更新心跳时间戳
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
    if ((motor == NULL) || (frame == NULL))
    {
        LOG_ERR("[dji_motor_err] tx handle Invalid arguments");
        return -EINVAL;
    }
    motor_dji_data_t *data = (motor_dji_data_t *)motor->data;
    const motor_dji_config_t *config = (const motor_dji_config_t *)motor->config;
    if (data == NULL || config == NULL)
    {
        LOG_ERR("[dji_motor_err] tx handle data or config NULL");
        return -EINVAL;
    }
    // LOG_INF("motor tx fillbuffer handler called, control_mode=%d, tx_id=%03X", config->control_mode, config->tx_id);
    switch (config->control_mode)
    {
        case MOTOR_DJI_CONTROL_TORQUE:
        case MOTOR_DJI_CONTROL_VELOCITY:
        {
            frame->dlc = 8;
            frame->flags = 0;
            k_spinlock_key_t key = k_spin_lock(&data->lock);
            int diff = config->rx_id & 0x0F;
            if (diff <= 0 || diff > 8) {
                LOG_ERR("[dji_motor_err] tx handle invalid id difference: tx_id=%d, rx_id=%d", config->tx_id, config->rx_id);
                k_spin_unlock(&data->lock, key);
                return -EINVAL;
            }
            int off = (diff > 4) ? (diff - 4) : diff;
            if (off <= 0 || off > 4) {
                LOG_ERR("[dji_motor_err] tx handle computed off out of range: %d", off);
                k_spin_unlock(&data->lock, key);
                return -EINVAL;
            }
            int idx = 2 * (off - 1);
            if ((idx + 2) > 8) {
                LOG_ERR("[dji_motor_err] tx handle target index overflow: idx=%d", idx);
                k_spin_unlock(&data->lock, key);
                return -EFAULT;
            }
            memcpy(&frame->data[idx], &data->motor_data.tx_data[0], 2);
            k_spin_unlock(&data->lock, key);
            return 0;
        }
        default:
        {
            LOG_ERR("[dji_motor_err] tx handle unknown control mode: %d", config->control_mode);
            return -EINVAL;
        }
    }
    return -EINVAL; // should not reach here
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
    if(dev == NULL)
    {
        LOG_ERR("[dji_motor_err] update serialized Invalid arguments");
        return -EINVAL;
    }
    motor_dji_data_t *data = dev->data;
    const motor_dji_config_t *config = dev->config;
    if (data == NULL || config == NULL)
    {
        LOG_ERR("[dji_motor_err] update serialized data or config NULL");
        return -EINVAL;
    }
    k_spinlock_key_t key = k_spin_lock(&data->lock);
    switch(config->control_mode)
    {
        case MOTOR_DJI_CONTROL_TORQUE:
        case MOTOR_DJI_CONTROL_VELOCITY:
            data->motor_data.tx_data[0] = (uint8_t)((bus_current >> 8) & 0xFF);
            data->motor_data.tx_data[1] = (uint8_t)(bus_current & 0xFF);
            break;
        default:
            k_spin_unlock(&data->lock, key);
            return -EINVAL;
    }
    k_spin_unlock(&data->lock, key);
    return 0;
}

static const motor_config_t *motor_dji_get_config(const struct device *dev)
{
    const motor_dji_config_t *config = (const motor_dji_config_t *)dev->config;
    return config != NULL ? &config->common : NULL;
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

static int motor_dji_set_torque(const struct device *dev, float torque)
{
    const motor_dji_config_t *config = (const motor_dji_config_t *)dev->config;
    if (config == NULL || !isfinite(torque)) {
        return -EINVAL;
    }
    float bus_current = motor_dji_torque_to_current(config, torque);
    const float current_limit = config->motor_type == MOTOR_DJI_TYPE_M2006 ? 10000.0F : 16384.0F;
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
int motor_dji_update_heartbeat_status(const struct device *dev)
{
    if (dev == NULL) {
        LOG_ERR("[dji_motor_err] update heartbeat Invalid arguments");
        return -EINVAL;
    }

    motor_dji_data_t *data = dev->data;
    if (data == NULL) {
        LOG_ERR("[dji_motor_err] update heartbeat data NULL");
        return -EINVAL;
    }

    const motor_dji_config_t *config = (const motor_dji_config_t *)data->motor_data.interface_ptr;
    uint64_t current_tick = (uint64_t)k_uptime_get();

    k_spinlock_key_t key = k_spin_lock(&data->lock);
    uint64_t last_tick = data->motor_data.heartbeat_status.heartbeat_timestamp;
    bool prev_alive = data->motor_data.heartbeat_status.is_alive;

	if (last_tick == 0U) {
		LOG_WRN_RATELIMIT_RATE(1000,
			"[dji_motor_err] motor offline! no first CAN frame received (%s, rx=0x%03x)",
			(config != NULL && config->motor_label != NULL) ? config->motor_label : "unknown",
			(config != NULL) ? (unsigned int)config->rx_id : 0U);
		data->motor_data.heartbeat_status.is_alive = false;
		k_spin_unlock(&data->lock, key);
		return 0;
	}

    uint64_t elapsed = current_tick - last_tick;

    /* 如果超过阈值没有收到心跳，则认为电机掉线：清零接收值并在离线边沿告警一次 */
    if (elapsed > (uint64_t)CONFIG_BLDCM_HEARTBEAT_OFFLINE_TIMEOUT_MS) {
        data->motor_data.heartbeat_status.is_alive = false;

        /* 只有从在线->离线时，才清零并告警；避免每次轮询刷屏 */
        if (prev_alive) {
            memset(&data->motor_data.rx_data, 0, sizeof(data->motor_data.rx_data));
            LOG_ERR("[dji_motor_err] motor offline (%s, rx=0x%03x): no CAN frames for %llu ms",
                    (config != NULL && config->motor_label != NULL) ? config->motor_label : "unknown",
                    (config != NULL) ? (unsigned int)config->rx_id : 0U,
                    (unsigned long long)elapsed);
        }
    } else {
        /* 心跳在窗口内：确保在线 */
        data->motor_data.heartbeat_status.is_alive = true;
    }

    k_spin_unlock(&data->lock, key);

    return 0;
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

    if ((config == NULL) || (data == NULL)) {
        LOG_ERR("[dji_motor_err] register Invalid arguments");
        return -EINVAL;
    }

    if (!device_is_ready(config->can_dev)) {
        LOG_ERR("[dji_motor_err] CAN device not ready");
        return -ENODEV;
    }

    if (data->registered)
    {
        LOG_WRN("[dji_motor_err] motor already registered,please check your code");
        return -EALREADY;
    }
#if defined(CONFIG_CAN_RX_MANAGER)
    if ((config->rx_mgr == NULL) || !device_is_ready(config->rx_mgr)) {
        LOG_ERR("[dji_motor_err] RX manager not ready");
        return -ENODEV;
    }
#endif
#if defined(CONFIG_CAN_TX_MANAGER)
    if ((config->tx_mgr == NULL) || !device_is_ready(config->tx_mgr)) {
        LOG_ERR("[dji_motor_err] TX manager not ready");
        return -ENODEV;
    }
#endif

    // can 过滤器
    struct can_filter filter = {
        .id = config->rx_id & CAN_STD_ID_MASK,
        .mask = CAN_STD_ID_MASK,
        .flags = 0,
    };
    int rx_ret = -1;

#if defined(CONFIG_CAN_RX_MANAGER) // 将电机接收交给 CAN RX 管理器处理
    rx_ret = can_rx_manager_register(config->rx_mgr, &filter, motor_dji_can_rx_handler, (void *)dev);
    if (rx_ret < 0) {
        LOG_ERR("[dji_motor_err] Failed to register motor on RxManager: %d", rx_ret);
        return rx_ret;
    }
    else LOG_INF("Motor (%s) registered on RxManager, CAN RX ID: 0x%03X  slotID: %d", config->motor_label, config->rx_id, rx_ret);
    data->rxmanager_slot_id = rx_ret;
#else
    LOG_INF("Motor (%s) did not register on RxManager, CAN RX ID: 0x%03X", config->motor_label, config->rx_id);
#endif


#if defined(CONFIG_CAN_TX_MANAGER)
    int tx_ret = -1;
    tx_ret = can_tx_manager_register(config->tx_mgr, config->tx_id, config->rx_id, 8, 0, data->tx_freq,
                                        motor_dji_can_tx_fillbuffer_handler, (void *)dev);
    if (tx_ret < 0) {
        LOG_ERR("[dji_motor_err] Failed to register CAN TX filter: %d", tx_ret);
        return tx_ret;
    }
    else LOG_INF("Motor (%s) registered on TxManager, CAN TX ID: 0x%03X", config->motor_label, config->tx_id);
#else
    LOG_INF("Motor (%s) did not register on TxManager, CAN TX ID: 0x%03X", config->motor_label, config->tx_id);
#endif

    data->registered = true;
    data->motor_data.tx_data[0] = 0;
    data->motor_data.interface_ptr = (void *)config;
    data->motor_data.rx_data.valid_mask = 0U;
    data->motor_data.heartbeat_status.is_alive = false;
    data->motor_data.heartbeat_status.heartbeat_timestamp = 0;
    return 0;
}

/**
 * @brief 暴露给中间件获取电机数据的接口，Atention!!!!!:
 *        这里直接返回了 Rx_data 的指针，上层不可更改
 *        此外因为大部分mcu都是单核的，主线程和中断不会并发执行，所以是安全的
 *        如果在多核平台上使用，请自行加锁保护！！！！！或者改成双缓冲及快照
 *
 * @param dev
 * @return const motor_rx_data_t*
 */
static int motor_dji_can_get_rxdata(const struct device *dev, motor_rx_data_t *rx)
{
    if (dev == NULL || rx == NULL) {
        return -EINVAL;
    }
    motor_dji_data_t *data = dev->data;
    if (data == NULL) {
        return -EINVAL;
    }
    k_spinlock_key_t key = k_spin_lock(&data->lock);
    *rx = data->motor_data.rx_data;
    k_spin_unlock(&data->lock, key);
    return 0;
}


/**
 * @brief 暴露给中间件的修改发送频率接口，修改后会立即生效
 *
 * @param dev
 * @param new_freq
 * @return int
 */
static int motor_dji_can_change_tx_freq(const struct device *dev, uint16_t new_freq)
{
    motor_dji_data_t *data = dev->data;
    if (data == NULL) {
        LOG_ERR("[dji_motor_err] change transmit frequency Invalid arguments");
        return -EINVAL;
    }
    k_spinlock_key_t key = k_spin_lock(&data->lock);
    data->tx_freq = new_freq;
    k_spin_unlock(&data->lock, key);
    LOG_WRN("[dji_motor] Tx frequency changed to %u Hz", new_freq);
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
    int ret = motor_dji_update_heartbeat_status(dev);
    if (ret < 0) {
        return ret;
    }

    motor_dji_data_t *data = dev->data;
    if (data == NULL) {
        return -EINVAL;
    }

    k_spinlock_key_t key = k_spin_lock(&data->lock);
    bool alive = data->motor_data.heartbeat_status.is_alive;
    k_spin_unlock(&data->lock, key);

    return alive ? 1 : 0;
}

static void motor_dji_get_report(const struct device *dev, motor_report_t *report)
{
    motor_dji_data_t *data = (motor_dji_data_t *)dev->data;
    const motor_dji_config_t *config = (const motor_dji_config_t *)dev->config;
    if (data == NULL || config == NULL || report == NULL) {
        __ASSERT(false, "invalid DJI report arguments");
        return;
    }
    memset(report, 0, sizeof(*report));
    if (motor_dji_can_get_heartbeat_status(dev) <= 0) {
        return;
    }
    k_spinlock_key_t key = k_spin_lock(&data->lock);
    const motor_rx_data_t rx_snapshot = data->motor_data.rx_data;
    report->angle = data->accumulated_angle;
    k_spin_unlock(&data->lock, key);
    const motor_rx_data_t *rx = &rx_snapshot;
    if (motor_rx_has(rx, MOTOR_RX_VALID_ENCODER) && config->common.encoder_cpr != 0U) {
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
    .motor_register = motor_dji_can_register_motor,
    .change_tx_freq = motor_dji_can_change_tx_freq,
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

    if (!device_is_ready(config->can_dev)) {
        return -ENODEV;
    }

    int start_ret = can_start(config->can_dev);
    if ((start_ret < 0) && (start_ret != -EALREADY))
    {
        LOG_ERR("[dji_motor_err] Failed to start CAN device, error: %d", start_ret);
        return start_ret;
    }

#if defined(CONFIG_CAN_RX_MANAGER)
    if ((config->rx_mgr == NULL) || !device_is_ready(config->rx_mgr)) {
        __ASSERT(false, "[dji_motor_err] RX manager not ready for device %s", dev->name);
        return -ENODEV;
    }
#endif
#if defined(CONFIG_CAN_TX_MANAGER)
    if ((config->tx_mgr == NULL) || !device_is_ready(config->tx_mgr)) {
        __ASSERT(false, "[dji_motor_err] TX manager not ready for device %s", dev->name);
        return -ENODEV;
    }
#endif

    data->registered = false;
    memset(&data->motor_data, 0, sizeof(data->motor_data));
    data->motor_data.interface_ptr = (void *)config;
    data->motor_data.rx_data.valid_mask = 0U;
    data->motor_data.heartbeat_status.is_alive = false;
    data->motor_data.heartbeat_status.heartbeat_timestamp = 0;
    data->last_encoder = 0;
    data->encoder_initialized = false;
    data->accumulated_angle = 0.0f;

#if defined(CONFIG_BLDCM_HEARTBEAT_AUTOCHECK)
    data->dev_self = dev;
    k_work_init_delayable(&data->hb_work, motor_dji_hb_work_handler);
    (void)k_work_schedule(&data->hb_work, K_MSEC(CONFIG_BLDCM_HEARTBEAT_POLL_PERIOD_MS));
#endif

    return 0;
}


/* ---------- Devicetree helpers ---------- */

/* 获取 control-mode enum 的索引；未配置则返回 -1 */
#define MOTOR_DJI_CONTROL_MODE(inst) \
    COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, control_mode), (DT_INST_ENUM_IDX(inst, control_mode)), (-1))

#define MOTOR_DJI_TYPE(inst) \
    COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, motor_type), (DT_INST_ENUM_IDX(inst, motor_type)), (-1))

#define MOTOR_DJI_TORQUE_MAX(inst) \
    ((MOTOR_DJI_TYPE(inst) == MOTOR_DJI_TYPE_M3508) ? 0.4f : \
     ((MOTOR_DJI_TYPE(inst) == MOTOR_DJI_TYPE_M2006) ? 1.8f : \
      ((MOTOR_DJI_TYPE(inst) == MOTOR_DJI_TYPE_M6020) ? 2.223f : 0.0f)))

#define MOTOR_DJI_DEFINE(inst) \
    static const motor_dji_config_t motor_dji_cfg_##inst = { \
        .common = { \
            .encoder_cpr = (uint16_t)DT_INST_PROP(inst, encoder_cpr), \
            .gear_ratio = (uint8_t)DT_INST_PROP(inst, gear_ratio), \
            .speed_min = -32768.0f, .speed_max = 32767.0f, \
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
            .rx_mgr = COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, rx_manager), \
                          (DEVICE_DT_GET(DT_INST_PHANDLE(inst, rx_manager))), (NULL)), \
        )) \
        IF_ENABLED(CONFIG_CAN_TX_MANAGER, ( \
            .tx_mgr = COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, tx_manager), \
                          (DEVICE_DT_GET(DT_INST_PHANDLE(inst, tx_manager))), (NULL)), \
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

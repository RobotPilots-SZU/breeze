/*
 * Copyright (c) 2025 RobotPilots-SZU
 * SPDX-License-Identifier: Apache-2.0
 * author: Sassinak
 */

#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT rp_dm_can_motor

#include "dm_protocol.h"
#include <zephyr/sys/util_macro.h>
#include <errno.h>
#include <string.h>
#include <stddef.h>
#include <zephyr/devicetree.h>
#include <zephyr/sys/slist.h>

int motor_dm_update_heartbeat_status(const struct device *dev);

/**
 * @brief 心跳自动检测工作处理函数
 *
 */
#if defined(CONFIG_BLDCM_HEARTBEAT_AUTOCHECK)
static void motor_dm_hb_work_handler(struct k_work *work)
{
	struct k_work_delayable *dwork =
		k_work_delayable_from_work(work); // 获取 k_work_delayable 指针
	motor_dm_data_t *data =
		CONTAINER_OF(dwork, motor_dm_data_t, hb_work); // 获取 motor_dm_data_t 指针

	if (data->dev_self != NULL) {
		(void)motor_dm_update_heartbeat_status(data->dev_self);
		(void)k_work_schedule(
			&data->hb_work,
			K_MSEC(CONFIG_BLDCM_HEARTBEAT_POLL_PERIOD_MS)); // 重新调度下一次心跳检测
	}
}
#endif

#if defined(CONFIG_CAN_RX_MANAGER)
static void motor_dm_can_rx_handler(const struct can_frame *frame, void *user_data)
{
    struct device *motor_dev = (struct device *)user_data;
	if ((motor_dev == NULL) || (frame == NULL)) {
		LOG_ERR("[dm_motor_err] rx handle Invalid arguments");
		return;
	}

    motor_dm_data_t *data = (motor_dm_data_t *)motor_dev->data; // 获取 motor 数据结构体指针
	const motor_dm_config_t *config = (const motor_dm_config_t *)motor_dev->config; // 获取 motor 配置结构体指针
	if ((frame->flags & CAN_FRAME_RTR) != 0U) {
		LOG_ERR("[dm_motor_err] RTR frame received");
		return;
	}

    if (frame->dlc < 8U) {
        LOG_ERR("[dm_motor_err] short RX frame: dlc=%u", frame->dlc);
        return;
    }
    int ret = 0;
    bool store_response = false;
    if(config->control_mode == MOTOR_DM_MODE_MULTI_TORQUE)
    {
        LOG_WRN_RATELIMIT_RATE(1000, "[dm_motor_wrn]: boardcast mode is not supported yet, received frame with ID: 0x%X", frame->id);
        return;
    }
    else if((frame->data[0] & 0x0F) == config->tx_id)
    {
        motor_rx_data_t rx = {0};
        ret = motor_dm_receive_data(config, &rx, frame);
        if (ret == 0) {
            k_spinlock_key_t key = k_spin_lock(&data->lock);
            data->motor_data.rx_data = rx;
            data->motor_data.heartbeat_status.is_alive = true;
            data->motor_data.heartbeat_status.heartbeat_timestamp = (uint64_t)k_uptime_get();
            k_spin_unlock(&data->lock, key);
        }
    }
    else
    {
        switch(frame->data[2])
        {
            case DM_CMD_R_REG:
            {
                motor_register_data_t reg_snapshot;
                if (motor_dm_readreg_back(&reg_snapshot, frame)) {
                    k_spinlock_key_t key = k_spin_lock(&data->lock);
                    data->register_data = reg_snapshot;
                    k_spin_unlock(&data->lock, key);
                }
                break;
            }
            case DM_CMD_W_REG:  // 不需要处理
                break;
            case DM_CMD_STORE:
				store_response = true;
				break;
            default:
                LOG_ERR("[dm_motor_err] Received frame with unrecognized command: 0x%02X", frame->data[2]);
                break;
        }
    }
    if (store_response) {
        motor_dm_storereg_back(frame);
    }
    if (ret != 0) {
        LOG_ERR("[dm_motor_err] Failed to process received data: %d", ret);
    }
}
#endif

#if defined(CONFIG_CAN_TX_MANAGER)
static int motor_dm_can_tx_fillbuffer_handler(struct can_frame *frame, void *user_data)
{
    struct device *motor_dev = (struct device *)user_data;
	if ((motor_dev == NULL) || (frame == NULL)) {
		LOG_ERR("[dm_motor_err] tx fillbuffer handle Invalid arguments");
		return -EINVAL;
	}

    motor_dm_data_t *data = (motor_dm_data_t *)motor_dev->data; // 获取 motor 数据结构体指针
	const motor_dm_config_t *config = (const motor_dm_config_t *)motor_dev->config; // 获取 motor 配置结构体指针

	 // 加锁保护 motor_data
		switch(config->control_mode)
	{
		case MOTOR_DM_MODE_MULTI_TORQUE:
		{
			k_spinlock_key_t key = k_spin_lock(&data->lock);
			frame->dlc = 8;
			frame->flags = 0;
			memcpy(&frame->data[data->multi_torque_offset], &data->motor_data.tx_data[0], 2);
			k_spin_unlock(&data->lock, key);
			return 0;
		}
		case MOTOR_DM_MODE_MIT:
		case MOTOR_DM_MODE_POSITION_SPEED:
		{	k_spinlock_key_t key = k_spin_lock(&data->lock);
			frame->dlc = 8;
			frame->flags = 0;
			memcpy(&frame->data[0], &data->motor_data.tx_data[0], 8);
			k_spin_unlock(&data->lock, key);
			return 0;
		}
		case MOTOR_DM_MODE_SPEED:
		{	k_spinlock_key_t key = k_spin_lock(&data->lock);
			frame->dlc = 4;
			frame->flags = 0;
			memcpy(&frame->data[0], &data->motor_data.tx_data[0], 4);
			k_spin_unlock(&data->lock, key);
			return 0;
		}
		default:
		{	LOG_ERR("[dm_motor_err] tx handle invalid control mode: %d", config->control_mode);
			return -EINVAL;
		}
	}
	return 0;
}
#endif

/**
 * @brief 单电机注册接口，通过 motor_id 识别电机实例，配置了can的接收过滤器
 *
 * @param dev
 * @return int
 */
static int motor_dm_can_register_motor(const struct device *dev)
{
	if (dev == NULL) {
		return -EINVAL;
	}
	const motor_dm_config_t *config = dev->config;
	motor_dm_data_t *data = dev->data;

	if ((config == NULL) || (data == NULL)) {
		LOG_ERR("[dm_motor_err] register Invalid arguments");
		return -EINVAL;
	}

	if (!device_is_ready(config->can_dev)) {
		LOG_ERR("[dm_motor_err] CAN device not ready");
		return -ENODEV;
	}

	if (data->registered) {
		LOG_WRN("[dm_motor_err] motor already registered,please check your code");
		return -EALREADY;
	}
#if defined(CONFIG_CAN_RX_MANAGER)
	if ((config->rx_mgr == NULL) || !device_is_ready(config->rx_mgr)) {
		LOG_ERR("[dm_motor_err] RX manager not ready");
		return -ENODEV;
	}
#endif
#if defined(CONFIG_CAN_TX_MANAGER)
	if ((config->tx_mgr == NULL) || !device_is_ready(config->tx_mgr)) {
		LOG_ERR("[dm_motor_err] TX manager not ready");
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
	rx_ret = can_rx_manager_register(config->rx_mgr, &filter, motor_dm_can_rx_handler,
					 (void *)dev);
	if (rx_ret < 0) {
		LOG_ERR("[dm_motor_err] Failed to register motor on RxManager: %d", rx_ret);
		return rx_ret;
	} else {
		LOG_INF("Motor (%s) registered on RxManager, CAN RX ID: 0x%03X  slotID: %d",
			config->motor_label, config->rx_id, rx_ret);
	}
	data->rxmanager_slot_id = rx_ret;
#endif

#if defined(CONFIG_CAN_TX_MANAGER)
	int tx_ret = -1;
	tx_ret = can_tx_manager_register(config->tx_mgr, config->tx_id, config->rx_id, 8, 0, data->tx_freq,
					 motor_dm_can_tx_fillbuffer_handler, (void *)dev);
	if (tx_ret < 0) {
		LOG_ERR("[dm_motor_err] Failed to register CAN TX filter: %d", tx_ret);
		return tx_ret;
	} else {
		LOG_INF("Motor (%s) registered on TxManager, CAN TX ID: 0x%03X",
			config->motor_label, config->tx_id);
	}
#else
	LOG_INF("Motor (%s) did not register on TxManager, CAN TX ID: 0x%03X", config->motor_label,
		config->tx_id);
#endif

	data->registered = true;
	data->motor_data.tx_data[0] = 0;
	data->motor_data.rx_data.valid_mask = 0U;
	data->motor_data.heartbeat_status.is_alive = false;
	data->motor_data.heartbeat_status.heartbeat_timestamp = 0;
	return 0;
}

int motor_dm_update_heartbeat_status(const struct device *dev)
{
	if (dev == NULL) {
		LOG_ERR("[dm_motor_err] update heartbeat Invalid arguments");
		return -EINVAL;
	}

	motor_dm_data_t *data = dev->data;
	if (data == NULL) {
		LOG_ERR("[dm_motor_err] update heartbeat data NULL");
		return -EINVAL;
	}
	uint64_t elapsed = 0;
	const motor_dm_config_t *config = (const motor_dm_config_t *)dev->config;

	k_spinlock_key_t key = k_spin_lock(&data->lock);
	uint64_t last_tick = data->motor_data.heartbeat_status.heartbeat_timestamp;
	uint64_t current_tick = (uint64_t)k_uptime_get();
	bool prev_alive = data->motor_data.heartbeat_status.is_alive;

	/* 尚未收到过任何帧时，每隔 1s 告警一次，避免静默失败。 */
	if (last_tick == 0U) {
		LOG_WRN_RATELIMIT_RATE(1000,
			"[dm_motor_err] motor offline! no first CAN frame received (%s, rx=0x%03x)",
			(config != NULL && config->motor_label != NULL) ? config->motor_label : "unknown",
			(config != NULL) ? (unsigned int)config->rx_id : 0U);
		data->motor_data.heartbeat_status.is_alive = false;
		k_spin_unlock(&data->lock, key);
		return 0;
	}
	elapsed = current_tick - last_tick;
	/* 如果超过阈值没有收到心跳，则认为电机掉线：清零接收值并在离线边沿告警一次 */
	if (elapsed > (uint64_t)CONFIG_BLDCM_HEARTBEAT_OFFLINE_TIMEOUT_MS) {
		data->motor_data.heartbeat_status.is_alive = false;

		/* 只有从在线->离线时，才清零并告警；避免每次轮询刷屏 */
		if (prev_alive) {
			memset(&data->motor_data.rx_data, 0, sizeof(data->motor_data.rx_data));
			LOG_ERR("[dm_motor_err] motor offline (%s, rx=0x%03x): no CAN frames for "
				"%llu ms",
				(config != NULL && config->motor_label != NULL) ? config->motor_label
									  : "unknown",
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

static int motor_dm_can_change_tx_freq(const struct device *dev, uint16_t new_freq)
{
    motor_dm_data_t *data = dev->data;
    if (data == NULL) {
        LOG_ERR("[dm_motor_err] change transmit frequency Invalid arguments");
        return -EINVAL;
    }
    k_spinlock_key_t key = k_spin_lock(&data->lock);
    data->tx_freq = new_freq;
    k_spin_unlock(&data->lock, key);
    LOG_WRN("[dm_motor] Tx frequency changed to %u Hz", new_freq);
    return 0;
}

static int motor_dm_can_get_heartbeat_status(const struct device *dev)
{
    int ret = motor_dm_update_heartbeat_status(dev);
    if (ret < 0) {
        return ret;
    }

    motor_dm_data_t *data = dev->data;

    k_spinlock_key_t key = k_spin_lock(&data->lock);
    bool alive = data->motor_data.heartbeat_status.is_alive;
    k_spin_unlock(&data->lock, key);

    return alive ? 1 : 0;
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
static int motor_dm_can_get_rxdata(const struct device *dev, motor_rx_data_t *rx)
{
    if (dev == NULL || rx == NULL) {
        return -EINVAL;
    }
    motor_dm_data_t *data = dev->data;
    if (data == NULL) {
        return -EINVAL;
    }
    k_spinlock_key_t key = k_spin_lock(&data->lock);
    *rx = data->motor_data.rx_data;
    k_spin_unlock(&data->lock, key);
    return 0;
}

static const motor_config_t *motor_dm_get_config(const struct device *dev)
{
	const motor_dm_config_t *config = (const motor_dm_config_t *)dev->config;
	return config != NULL ? &config->common : NULL;
}

static uint32_t motor_dm_get_capabilities(const struct device *dev)
{
	const motor_dm_config_t *config = (const motor_dm_config_t *)dev->config;
	if (config == NULL) {
		return 0U;
	}
	switch (config->control_mode) {
	case MOTOR_DM_MODE_MIT:
		return MOTOR_CAP_TORQUE;
	case MOTOR_DM_MODE_POSITION_SPEED:
		return MOTOR_CAP_POSITION;
	case MOTOR_DM_MODE_SPEED:
		return MOTOR_CAP_SPEED;
	default:
		return 0U;
	}
}

static int motor_dm_set_torque(const struct device *dev, float torque)
{
	const motor_dm_config_t *config = (const motor_dm_config_t *)dev->config;
	if (config == NULL || !isfinite(torque)) {
		return -EINVAL;
	}
	if (config->control_mode != MOTOR_DM_MODE_MIT) {
		return -ENOTSUP;
	}
	const float motor_torque = torque / (float)config->common.gear_ratio;
	return motor_dm_encode_mit_command(dev, 0.0F, 0.0F, 0.0F, 0.0F,
						 CLAMP(motor_torque, config->parameter_limits.torque_min, config->parameter_limits.torque_max));
}

static int motor_dm_set_speed(const struct device *dev, float speed)
{
	const motor_dm_config_t *config = (const motor_dm_config_t *)dev->config;
	if (config == NULL || !isfinite(speed)) {
		return -EINVAL;
	}
	const float motor_speed = speed * (float)config->common.gear_ratio * 0.10471975512F;
	if (config->control_mode == MOTOR_DM_MODE_SPEED) {
		return motor_dm_velocity_control(dev, CLAMP(motor_speed, config->parameter_limits.velocity_min, config->parameter_limits.velocity_max));
	}
	return -ENOTSUP;
}

static int motor_dm_set_position(const struct device *dev, float output_position)
{
	const motor_dm_config_t *config = (const motor_dm_config_t *)dev->config;
	if (config == NULL || !isfinite(output_position)) {
		return -EINVAL;
	}
	/* output_position is in degrees; motor_position is in radians. */
	const float motor_position = output_position * (float)config->common.gear_ratio * 0.01745329252F;
	const float position = CLAMP(motor_position, config->parameter_limits.position_min, config->parameter_limits.position_max);
	if (config->control_mode == MOTOR_DM_MODE_POSITION_SPEED) {
		return motor_dm_position_velocity_control(dev, position, config->parameter_limits.velocity_max);
	}
	return -ENOTSUP;
}

static void motor_dm_get_report(const struct device *dev, motor_report_t *report)
{
	const motor_dm_config_t *config = (const motor_dm_config_t *)dev->config;
	motor_dm_data_t *data = (motor_dm_data_t *)dev->data;
	if (config == NULL || data == NULL || report == NULL) {
		__ASSERT(false, "invalid DM report arguments");
		return;
	}
	memset(report, 0, sizeof(*report));
	if (motor_dm_can_get_heartbeat_status(dev) <= 0) {
		return;
	}
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	const motor_rx_data_t rx_snapshot = data->motor_data.rx_data;
	k_spin_unlock(&data->lock, key);
	const motor_rx_data_t *rx = &rx_snapshot;
	if (!motor_rx_has(rx, MOTOR_RX_TYPE_DM)) {
		return;
	}
	report->angle = rx->specific_data.dm.position * 57.295779513F /
					config->common.gear_ratio;
	report->speed = rx->specific_data.dm.velocity * 9.549296586F /
					config->common.gear_ratio;
	report->torque = rx->specific_data.dm.torque * config->common.gear_ratio;
	report->temp = rx->specific_data.dm.motor_temp;
	report->valid_mask = MOTOR_REPORT_VALID_ANGLE | MOTOR_REPORT_VALID_SPEED |
					 MOTOR_REPORT_VALID_TORQUE | MOTOR_REPORT_VALID_TEMPERATURE;
}

static void motor_dm_get_status(const struct device *dev, motor_status_t *status)
{
	status->online = motor_dm_can_get_heartbeat_status(dev) > 0;
}

const dm_special_api_t motor_dm_can_special_api = {
    .dm_read_reg = motor_dm_read_register,
    .dm_write_reg = motor_dm_write_register,
    .dm_store_reg = motor_dm_store,
    .dm_save_zero = motor_dm_save_zero_pos,
    .dm_mit_control = motor_dm_encode_mit_command,
    .dm_posvel_control = motor_dm_position_velocity_control,
    .dm_vel_control = motor_dm_velocity_control,
};


const motor_driver_api_t motor_dm_can_api = {
	.motor_register = motor_dm_can_register_motor,
    .is_online = motor_dm_can_get_heartbeat_status,
	.set_torque_current = NULL,
	.change_tx_freq = motor_dm_can_change_tx_freq,
    .get_rx_data = motor_dm_can_get_rxdata,
	.clear_error = motor_dm_clear_error,
	.disable = motor_dm_disable,
	.enable = motor_dm_enable,
	.stop = NULL,
	.get_config = motor_dm_get_config,
	.get_capabilities = motor_dm_get_capabilities,
	.set_torque = motor_dm_set_torque,
	.set_speed = motor_dm_set_speed,
	.set_position = motor_dm_set_position,
	.get_report = motor_dm_get_report,
	.get_status = motor_dm_get_status,
    .dm_api = &motor_dm_can_special_api,
};


/**
 * @brief dm电机实例的初始化
 *
 * @param dev
 * @return int
 */
int motor_dm_can_init(const struct device *dev)
{
	const motor_dm_config_t *config = dev->config;
	motor_dm_data_t *data = dev->data;
	if (config == NULL || data == NULL) {
		return -EINVAL;
	}

	if (!device_is_ready(config->can_dev)) {
		return -ENODEV;
	}

	int start_ret = can_start(config->can_dev);
	if ((start_ret < 0) && (start_ret != -EALREADY)) {
		LOG_ERR("[dm_motor_err] Failed to start CAN device, error: %d", start_ret);
		return start_ret;
	}

#if defined(CONFIG_CAN_RX_MANAGER)
	if ((config->rx_mgr == NULL) || !device_is_ready(config->rx_mgr)) {
		return -ENODEV;
	}
#endif
#if defined(CONFIG_CAN_TX_MANAGER)
	if ((config->tx_mgr == NULL) || !device_is_ready(config->tx_mgr)) {
		return -ENODEV;
	}
#endif

	data->registered = false;
	if (config->control_mode == MOTOR_DM_MODE_MULTI_TORQUE) {
		const uint16_t diff = config->rx_id & 0x0FU;
		if (diff == 0U || diff > 8U) {
			LOG_ERR("[dm_motor_err] invalid multi-torque rx_id: 0x%03x", config->rx_id);
			return -EINVAL;
		}
		const uint16_t off = (diff > 4U) ? (diff - 4U) : diff;
		data->multi_torque_offset = (uint8_t)(2U * (off - 1U));
	}
	memset(&data->motor_data, 0, sizeof(data->motor_data));
	memset(&data->register_data, 0, sizeof(data->register_data));
	data->motor_data.rx_data.valid_mask = 0U;
	data->motor_data.heartbeat_status.is_alive = false;
	data->motor_data.heartbeat_status.heartbeat_timestamp = 0;

#if defined(CONFIG_BLDCM_HEARTBEAT_AUTOCHECK)
	data->dev_self = dev;
	k_work_init_delayable(&data->hb_work, motor_dm_hb_work_handler);
	(void)k_work_schedule(&data->hb_work, K_MSEC(CONFIG_BLDCM_HEARTBEAT_POLL_PERIOD_MS));
#endif

	return 0;
}

/* ---------- Devicetree helpers ---------- */

/* 获取 control-mode enum 的索引；未配置则返回 -1 */
#define MOTOR_DM_CONTROL_MODE(inst)                                                               \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, control_mode), (DT_INST_ENUM_IDX(inst, control_mode)), (-1))

#define MOTOR_DM_TYPE(inst)                                                                       \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, motor_type), (DT_INST_ENUM_IDX(inst, motor_type)), (-1))

#define MOTOR_DM_LIMIT_SCALE 1000.0f

#define MOTOR_DM_DEFINE(inst)                                                                                                                                                      \
	static const motor_dm_config_t motor_dm_cfg_##inst = {                                      \
		.common = {                                                                             \
			.encoder_cpr = (uint16_t)DT_INST_PROP(inst, encoder_cpr), \
			.gear_ratio = (uint8_t)DT_INST_PROP(inst, gear_ratio),                              \
			.position_min = -(float)(int32_t)DT_INST_PROP(inst, position_limit) / MOTOR_DM_LIMIT_SCALE * 57.295779513F / (float)DT_INST_PROP(inst, gear_ratio), \
			.position_max = (float)(int32_t)DT_INST_PROP(inst, position_limit) / MOTOR_DM_LIMIT_SCALE * 57.295779513F / (float)DT_INST_PROP(inst, gear_ratio), \
			.speed_min = -(float)(int32_t)DT_INST_PROP(inst, velocity_limit) / MOTOR_DM_LIMIT_SCALE * 9.549296586F / (float)DT_INST_PROP(inst, gear_ratio), \
			.speed_max = (float)(int32_t)DT_INST_PROP(inst, velocity_limit) / MOTOR_DM_LIMIT_SCALE * 9.549296586F / (float)DT_INST_PROP(inst, gear_ratio), \
			.torque_min = -(float)(int32_t)DT_INST_PROP(inst, torque_limit) / MOTOR_DM_LIMIT_SCALE * (float)DT_INST_PROP(inst, gear_ratio), \
			.torque_max = (float)(int32_t)DT_INST_PROP(inst, torque_limit) / MOTOR_DM_LIMIT_SCALE * (float)DT_INST_PROP(inst, gear_ratio), \
		},                                                                                     \
		.tx_id = (uint16_t)DT_INST_PROP(inst, tx_id),                                      \
		.rx_id = (uint16_t)DT_INST_PROP(inst, rx_id),                                      \
		.motor_label = DT_INST_PROP(inst, label),                                          \
		.motor_type = (motor_dm_type_t)MOTOR_DM_TYPE(inst),                               \
		.control_mode = (motor_dm_mode_t)MOTOR_DM_CONTROL_MODE(inst),                    \
		.can_dev = DEVICE_DT_GET(DT_INST_PHANDLE(inst, can_bus)),                          \
		.parameter_limits = {                                                                    \
			.velocity_max = (float)(int32_t)DT_INST_PROP(inst, velocity_limit) / MOTOR_DM_LIMIT_SCALE, \
			.velocity_min = -(float)(int32_t)DT_INST_PROP(inst, velocity_limit) / MOTOR_DM_LIMIT_SCALE, \
			.torque_max = (float)(int32_t)DT_INST_PROP(inst, torque_limit) / MOTOR_DM_LIMIT_SCALE, \
			.torque_min = -(float)(int32_t)DT_INST_PROP(inst, torque_limit) / MOTOR_DM_LIMIT_SCALE, \
			.position_max = (float)(int32_t)DT_INST_PROP(inst, position_limit) / MOTOR_DM_LIMIT_SCALE, \
			.position_min = -(float)(int32_t)DT_INST_PROP(inst, position_limit) / MOTOR_DM_LIMIT_SCALE, \
			.kp_max = (float)(int32_t)DT_INST_PROP_BY_IDX(inst, mit_param_limits, 0) / MOTOR_DM_LIMIT_SCALE, \
			.kp_min = (float)(int32_t)DT_INST_PROP_BY_IDX(inst, mit_param_limits, 1) / MOTOR_DM_LIMIT_SCALE, \
			.kd_max = (float)(int32_t)DT_INST_PROP_BY_IDX(inst, mit_param_limits, 2) / MOTOR_DM_LIMIT_SCALE, \
			.kd_min = (float)(int32_t)DT_INST_PROP_BY_IDX(inst, mit_param_limits, 3) / MOTOR_DM_LIMIT_SCALE, \
        },                                                                                     \
		IF_ENABLED(CONFIG_CAN_RX_MANAGER, ( \
			.rx_mgr = COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, rx_manager), \
				      (DEVICE_DT_GET(DT_INST_PHANDLE(inst, rx_manager))), (NULL)), \
		)) \
		IF_ENABLED(CONFIG_CAN_TX_MANAGER, ( \
			.tx_mgr = COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, tx_manager), \
			      (DEVICE_DT_GET(DT_INST_PHANDLE(inst, tx_manager))), (NULL)), \
		)) \
    };                                                                                         \
	static motor_dm_data_t motor_dm_data_##inst = {                                          \
		.tx_freq = (uint16_t)DT_INST_PROP(inst, tx_freq),                                    \
	};                                                                                         \
    DEVICE_DT_INST_DEFINE(inst, motor_dm_can_init, NULL, &motor_dm_data_##inst, \
                      &motor_dm_cfg_##inst, POST_KERNEL, CONFIG_BLDCM_INIT_PRIORITY, \
                  &motor_dm_can_api);

#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)
DT_INST_FOREACH_STATUS_OKAY(MOTOR_DM_DEFINE)
#endif

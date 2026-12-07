/*
 * Copyright (c) 2025 RobotPilots-SZU
 * SPDX-License-Identifier: Apache-2.0
 * author: Sassinak
 */

#include "drivers/bldcm/bldcm.h"
#include <drivers/bldcm/bldcm_dm.h>
#include <zephyr/logging/log.h>
#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT rp_dm_can_motor

#include "dm_protocol.h"
#include <zephyr/sys/util_macro.h>
#include <string.h>
#include <stddef.h>
#include <zephyr/devicetree.h>
#include <zephyr/sys/slist.h>

static int motor_dm_update_heartbeat_status(const struct device *dev);

/**
 * @brief 心跳自动检测工作处理函数
 *
 */
#if defined(CONFIG_BLDCM_HEARTBEAT_AUTOCHECK)
static void motor_dm_hb_work_handler(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	motor_dm_data_t *data = CONTAINER_OF(dwork, motor_dm_data_t, hb_work);

	(void)motor_dm_update_heartbeat_status(data->dev_self);
	int ret = k_work_schedule(&data->hb_work, K_MSEC(CONFIG_BLDCM_HEARTBEAT_POLL_PERIOD_MS));
	if (ret < 0)
	{
		LOG_ERR("Failed to schedule heartbeat check: %d", ret);
	}
}
#endif

#if defined(CONFIG_CAN_RX_MANAGER)
static void motor_dm_can_rx_handler(const struct can_frame *frame, void *user_data)
{
    struct device *motor_dev = (struct device *)user_data;

    motor_dm_data_t *data = (motor_dm_data_t *)motor_dev->data;
	const motor_dm_config_t *config = (const motor_dm_config_t *)motor_dev->config;

	if ((frame->flags & (CAN_FRAME_RTR | CAN_FRAME_IDE | CAN_FRAME_FDF)) != 0U ||
	    frame->dlc != 8U)
	{
		/* DM feedback uses eight-byte standard classic CAN data frames.  Frames
		 * from a shared bus may use other formats; they cannot update feedback
		 * or heartbeat and logging each one could flood the log.
		 */
		return;
	}

    if(config->control_mode == MOTOR_DM_MODE_MULTI_TORQUE)
    {
        LOG_WRN_RATELIMIT_RATE(1000, "broadcast feedback is not supported (CAN ID 0x%X)", frame->id);
        return;
    }

    if((frame->data[0] & 0x0F) == config->tx_id)
    {
        motor_rx_data_t rx = {0};
        motor_dm_receive_data(config, &rx, frame);
        k_spinlock_key_t key = k_spin_lock(&data->lock);

        data->motor_data.rx_data = rx;
        data->motor_data.heartbeat_status.is_alive = true;
        data->motor_data.heartbeat_status.heartbeat_timestamp = (uint64_t)k_uptime_get();

        k_spin_unlock(&data->lock, key);
    }
    else
    {
        switch(frame->data[2])
        {
            case DM_CMD_R_REG:
            {
                motor_register_data_t reg_snapshot;
                motor_dm_readreg_back(&reg_snapshot, frame);
                k_spinlock_key_t key = k_spin_lock(&data->lock);
                data->register_data = reg_snapshot;
                k_spin_unlock(&data->lock, key);
                break;
            }
            case DM_CMD_W_REG:
                /* The acknowledgement only repeats the requested value; it
                 * does not report the value actually stored by the motor. */
                break;
            case DM_CMD_STORE:
				motor_dm_storereg_back(frame);
				break;
            default:
                LOG_WRN_RATELIMIT_RATE(1000, "unrecognized response command: 0x%02X", frame->data[2]);
                break;
        }
    }
}
#endif

#if defined(CONFIG_CAN_TX_MANAGER)
static int motor_dm_can_tx_fillbuffer_handler(struct can_frame *frame, void *user_data)
{
    struct device *motor_dev = (struct device *)user_data;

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
		{	__ASSERT(false, "Invalid DM control mode");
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
	const motor_dm_config_t *config = dev->config;
	motor_dm_data_t *data = dev->data;
#if defined(CONFIG_CAN_RX_MANAGER)
	struct can_filter filter = {
		.id = config->rx_id,
		.mask = CAN_STD_ID_MASK,
		.flags = 0,
	};
	int rx_ret = can_rx_manager_register(config->rx_mgr, &filter, motor_dm_can_rx_handler,
					 (void *)dev);
	if (rx_ret < 0) {
		return rx_ret;
	}
#endif

#if defined(CONFIG_CAN_TX_MANAGER)
	int tx_ret = can_tx_manager_register(config->tx_mgr, config->tx_id, config->rx_id, 8, 0, data->tx_freq,
					 motor_dm_can_tx_fillbuffer_handler, (void *)dev);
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

static int motor_dm_update_heartbeat_status(const struct device *dev)
{
	motor_dm_data_t *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	uint64_t last_tick = data->motor_data.heartbeat_status.heartbeat_timestamp;
	uint64_t current_tick = (uint64_t)k_uptime_get();
	if (data->motor_data.heartbeat_status.is_alive &&
	    current_tick - last_tick > CONFIG_BLDCM_HEARTBEAT_OFFLINE_TIMEOUT_MS) {
		/* The offline state is exposed through is_online/get_status; logging here
		 * would duplicate the application's response to a communication timeout. */
		data->motor_data.heartbeat_status.is_alive = false;
		memset(&data->motor_data.rx_data, 0, sizeof(data->motor_data.rx_data));
	}
	bool alive = data->motor_data.heartbeat_status.is_alive;
	k_spin_unlock(&data->lock, key);
	return alive;
}

static int motor_dm_can_get_heartbeat_status(const struct device *dev)
{
    return motor_dm_update_heartbeat_status(dev);
}

static int motor_dm_can_get_rxdata(const struct device *dev, motor_rx_data_t *rx)
{
    motor_dm_data_t *data = dev->data;
    k_spinlock_key_t key = k_spin_lock(&data->lock);
    *rx = data->motor_data.rx_data;
    k_spin_unlock(&data->lock, key);
    return 0;
}

static const motor_config_t *motor_dm_get_config(const struct device *dev)
{
	const motor_dm_config_t *config = (const motor_dm_config_t *)dev->config;
	return &config->common;
}

static uint32_t motor_dm_get_capabilities(const struct device *dev)
{
	const motor_dm_config_t *config = (const motor_dm_config_t *)dev->config;
	switch (config->control_mode) {
	case MOTOR_DM_MODE_MIT:
		// MIT 模式对于通用api只认为能发扭矩. 如果需要使用位控/速控, 直接走dm特化api.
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
	__ASSERT(isfinite(torque), "Invalid torque");
	if (config->control_mode != MOTOR_DM_MODE_MIT) {
		return -ENOTSUP;
	}
	const float motor_torque = torque / (float)config->common.gear_ratio;
	motor_dm_encode_mit_command(dev, 0.0F, 0.0F, 0.0F, 0.0F,
				    CLAMP(motor_torque, config->parameter_limits.torque_min, config->parameter_limits.torque_max));
	return 0;
}

static int motor_dm_set_speed(const struct device *dev, float speed)
{
	const motor_dm_config_t *config = (const motor_dm_config_t *)dev->config;
	__ASSERT(isfinite(speed), "Invalid speed");
	const float motor_speed = speed * (float)config->common.gear_ratio * 0.10471975512F;
	// FIXME: mit模式也可以通过速度进行控制
	if (config->control_mode == MOTOR_DM_MODE_SPEED) {
		motor_dm_velocity_control(dev, CLAMP(motor_speed, config->parameter_limits.velocity_min, config->parameter_limits.velocity_max));
		return 0;
	}
	return -ENOTSUP;
}

static int motor_dm_set_position(const struct device *dev, float output_position)
{
	const motor_dm_config_t *config = (const motor_dm_config_t *)dev->config;
	__ASSERT(isfinite(output_position), "Invalid position");
	/* output_position is in degrees; motor_position is in radians. */
	const float motor_position = output_position * (float)config->common.gear_ratio * 0.01745329252F;
	const float position = CLAMP(motor_position, config->parameter_limits.position_min, config->parameter_limits.position_max);
	// FIXME: mit模式也可以通过位置进行控制
	if (config->control_mode == MOTOR_DM_MODE_POSITION_SPEED) {
		motor_dm_position_velocity_control(dev, position, config->parameter_limits.velocity_max);
		return 0;
	}
	return -ENOTSUP;
}

static void motor_dm_get_report(const struct device *dev, motor_report_t *report)
{
	const motor_dm_config_t *config = (const motor_dm_config_t *)dev->config;
	motor_dm_data_t *data = (motor_dm_data_t *)dev->data;
	memset(report, 0, sizeof(*report));
	if (motor_dm_can_get_heartbeat_status(dev) <= 0) {
		/* The empty report indicates that offline feedback is unavailable. */
		return;
	}
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	const motor_rx_data_t rx_snapshot = data->motor_data.rx_data;
	k_spin_unlock(&data->lock, key);
	const motor_rx_data_t *rx = &rx_snapshot;
	if (!motor_rx_has(rx, MOTOR_RX_TYPE_DM)) {
		/* A concurrent timeout may have cleared the snapshot after the online check. */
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
    .is_online = motor_dm_can_get_heartbeat_status,
	.set_torque_current = NULL,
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
static int motor_dm_can_init(const struct device *dev)
{
	const motor_dm_config_t *config = dev->config;
	motor_dm_data_t *data = dev->data;
	__ASSERT(device_is_ready(config->can_dev), "CAN device not ready");

	int start_ret = can_start(config->can_dev);
	if ((start_ret < 0) && (start_ret != -EALREADY)) {
		LOG_ERR("Failed to start CAN device, error: %d", start_ret);
		return start_ret;
	}

#if defined(CONFIG_CAN_RX_MANAGER)
	__ASSERT(device_is_ready(config->rx_mgr), "RX manager not ready");
#endif
#if defined(CONFIG_CAN_TX_MANAGER)
	__ASSERT(device_is_ready(config->tx_mgr), "TX manager not ready");
#endif

	if (config->control_mode == MOTOR_DM_MODE_MULTI_TORQUE) {
		const uint16_t diff = config->rx_id & 0x0FU;
		const uint16_t off = (diff > 4U) ? (diff - 4U) : diff;
		data->multi_torque_offset = (uint8_t)(2U * (off - 1U));
	}
	int ret = motor_dm_can_register_motor(dev);
	if (ret < 0) {
		return ret;
	}

#if defined(CONFIG_BLDCM_HEARTBEAT_AUTOCHECK)
	data->dev_self = dev;
	k_work_init_delayable(&data->hb_work, motor_dm_hb_work_handler);
	ret = k_work_schedule(&data->hb_work, K_MSEC(CONFIG_BLDCM_HEARTBEAT_POLL_PERIOD_MS));
	if (ret < 0) {
		LOG_ERR("Failed to schedule heartbeat check: %d", ret);
	}
#endif

	// 大喵电机需要使能才能用
	motor_dm_enable(dev);

	// 发0防止初始化就开转. TODO: 确认电机行为, 是否需要发送第一次
	if(config->control_mode == MOTOR_DM_MODE_MIT)
	{
		motor_dm_set_torque(dev, 0);
	}

	return 0;
}

/* ---------- Devicetree helpers ---------- */

/* 获取 control-mode enum 的索引；未配置则返回 -1 */
#define MOTOR_DM_CONTROL_MODE(inst) DT_INST_ENUM_IDX(inst, control_mode)

#define MOTOR_DM_TYPE(inst) DT_INST_ENUM_IDX(inst, motor_type)

#define MOTOR_DM_LIMIT_SCALE 1000.0f

#define MOTOR_DM_DEFINE(inst)                                                                                                                                                      \
	IF_ENABLED(CONFIG_CAN_RX_MANAGER, (BUILD_ASSERT(CONFIG_BLDCM_INIT_PRIORITY > CONFIG_CAN_RX_MANAGER_INIT_PRIORITY, "RX manager must initialize first");)) \
	IF_ENABLED(CONFIG_CAN_TX_MANAGER, (BUILD_ASSERT(CONFIG_BLDCM_INIT_PRIORITY > CONFIG_CAN_TX_MANAGER_INIT_PRIORITY, "TX manager must initialize first");)) \
	BUILD_ASSERT(DT_INST_PROP(inst, encoder_cpr) > 0 && DT_INST_PROP(inst, encoder_cpr) <= UINT16_MAX, "Invalid encoder CPR"); \
	BUILD_ASSERT(DT_INST_PROP(inst, gear_ratio) > 0 && DT_INST_PROP(inst, gear_ratio) <= UINT8_MAX, "Invalid gear ratio"); \
	BUILD_ASSERT(DT_INST_PROP(inst, rx_id) >= 0 && DT_INST_PROP(inst, rx_id) <= CAN_STD_ID_MASK, "Invalid RX ID"); \
	BUILD_ASSERT(DT_INST_PROP(inst, tx_id) >= 0 && DT_INST_PROP(inst, tx_id) <= CAN_STD_ID_MASK, "Invalid TX ID"); \
	BUILD_ASSERT(DT_INST_PROP(inst, tx_freq) >= 0 && DT_INST_PROP(inst, tx_freq) <= UINT16_MAX, "Invalid TX frequency"); \
	BUILD_ASSERT(MOTOR_DM_TYPE(inst) != 0, "Invalid motor type"); \
	BUILD_ASSERT(MOTOR_DM_CONTROL_MODE(inst) != MOTOR_DM_MODE_MULTI_TORQUE || ((DT_INST_PROP(inst, rx_id) & 15) >= 1 && (DT_INST_PROP(inst, rx_id) & 15) <= 8), "Invalid multi-torque RX ID"); \
	BUILD_ASSERT(DT_INST_PROP(inst, position_limit) > 0 && DT_INST_PROP(inst, velocity_limit) > 0 && DT_INST_PROP(inst, torque_limit) > 0, "Invalid motor limits"); \
	BUILD_ASSERT(DT_INST_PROP_LEN(inst, mit_param_limits) == 4, "Invalid MIT limits length"); \
	BUILD_ASSERT(DT_INST_PROP_BY_IDX(inst, mit_param_limits, 0) > DT_INST_PROP_BY_IDX(inst, mit_param_limits, 1) && DT_INST_PROP_BY_IDX(inst, mit_param_limits, 2) > DT_INST_PROP_BY_IDX(inst, mit_param_limits, 3), "Invalid MIT limits"); \
	static const motor_dm_config_t motor_dm_cfg_##inst = {                                      \
		.common = {                                                                             \
			.encoder_cpr = (uint16_t)DT_INST_PROP(inst, encoder_cpr), \
			.gear_ratio = (uint8_t)DT_INST_PROP(inst, gear_ratio),                              \
			.angle_reference = MOTOR_ANGLE_DEVICE_ZERO, \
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
			.rx_mgr = DEVICE_DT_GET(DT_INST_PHANDLE(inst, rx_manager)), \
		)) \
		IF_ENABLED(CONFIG_CAN_TX_MANAGER, ( \
			.tx_mgr = DEVICE_DT_GET(DT_INST_PHANDLE(inst, tx_manager)), \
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

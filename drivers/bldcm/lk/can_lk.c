/*
 * Copyright (c) 2025 RobotPilots-SZU
 * SPDX-License-Identifier: Apache-2.0
 * author: Sassinak
 */

#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT rp_lk_can_motor

#include "lk_protocol.h"
#include <zephyr/sys/util_macro.h>
#include <errno.h>
#include <string.h>
#include <stddef.h>
#include <zephyr/devicetree.h>
#include <zephyr/sys/slist.h>


static int motor_lk_update_heartbeat_status(const struct device *dev);
int motor_lk_can_heartbeat_probe(const struct device *dev);

static void motor_lk_update_angle(const motor_lk_config_t *config, motor_lk_data_t *data)
{
	const motor_rx_data_t *rx = &data->motor_data.rx_data;
	const uint16_t bound = config->common.encoder_cpr;
	const uint16_t encoder = (uint16_t)rx->encoder;
	int32_t delta = (int32_t)encoder - (int32_t)data->last_encoder;
	if (delta > (int32_t)bound / 2) {
		delta -= bound;
	} else if (delta < -(int32_t)bound / 2) {
		delta += bound;
	}
	data->accumulated_angle += (float)delta * 360.0F /
						       ((float)bound * config->common.gear_ratio);
	data->last_encoder = encoder;
}

/**
 * @brief 心跳自动检测工作处理函数
 *
 */
#if defined(CONFIG_BLDCM_HEARTBEAT_AUTOCHECK)
static void motor_lk_hb_work_handler(struct k_work *work)
{
	struct k_work_delayable *dwork =
		k_work_delayable_from_work(work); // 获取 k_work_delayable 指针
	motor_lk_data_t *data =
		CONTAINER_OF(dwork, motor_lk_data_t, hb_work); // 获取 motor_lk_data_t 指针

	/* The return value is the current online state; the update is the purpose here. */
	(void)motor_lk_update_heartbeat_status(data->dev_self);
	int ret = k_work_schedule(&data->hb_work, K_MSEC(CONFIG_BLDCM_HEARTBEAT_POLL_PERIOD_MS));
	if (ret < 0) {
		LOG_ERR("Failed to schedule heartbeat check: %d", ret);
	}
}
#endif

#if defined(CONFIG_CAN_RX_MANAGER)
// 修正回调类型，参数加const
static void motor_lk_can_rx_handler(const struct can_frame *frame, void *user_data)
{
	const struct device *motor_dev = (const struct device *)user_data;
	motor_lk_data_t *data = (motor_lk_data_t *)motor_dev->data; // 获取 motor 数据结构体指针
	const motor_lk_config_t *config =
		(const motor_lk_config_t *)motor_dev->config; // 获取 motor 配置结构体指针
	if ((frame->flags & (CAN_FRAME_RTR | CAN_FRAME_IDE | CAN_FRAME_FDF)) != 0U ||
	    frame->dlc != 8U) {
		/* LK feedback needs an eight-byte standard classic CAN data frame.
		 * Other frames cannot be parsed; ignoring them avoids flooding logs on a shared bus. */
		return;
	}
	bool encoder_frame = config->control_mode == MOTOR_LK_MODE_MULTI_TORQUE ||
	     frame->data[0] == READ_MOTOR_STATE2 || frame->data[0] == OPEN_LOOP_CONTROL ||
	     (frame->data[0] >= CLOSED_LOOP_CONTROL && frame->data[0] <= INCRE_POSITION_CONTROL2);
	if (encoder_frame &&
	    ((uint16_t)frame->data[6] | ((uint16_t)frame->data[7] << 8)) >= config->common.encoder_cpr)
	{
		LOG_WRN_RATELIMIT_RATE(1000, "Encoder value outside configured range (CAN ID 0x%03x)", frame->id);
		return;
	}

	k_spinlock_key_t key = k_spin_lock(&data->lock); // 加锁保护 motor_data
	uint64_t now = (uint64_t)k_uptime_get();
	bool had_encoder = motor_rx_has(&data->motor_data.rx_data, MOTOR_RX_VALID_ENCODER) &&
		now - data->motor_data.heartbeat_status.heartbeat_timestamp <=
			CONFIG_BLDCM_HEARTBEAT_OFFLINE_TIMEOUT_MS;
	int ret = 0;
	if (config->control_mode == MOTOR_LK_MODE_MULTI_TORQUE) {
		ret = motor_lk_multicontrol_iq(data, frame);
	} else {
		switch (frame->data[0]) {
		case READ_MOTOR_STATE1:
		case CLEAR_MOTOR_ERROR:
			ret = motor_lk_read_state_1(data, frame);
			break;
		case READ_MOTOR_STATE2:
		case OPEN_LOOP_CONTROL:
		case CLOSED_LOOP_CONTROL:
		case CLOSED_SPEED_CONTROL:
		case MULTI_POSITION_CONTROL1:
		case MULTI_POSITION_CONTROL2:
		case SINGLE_POSITION_CONTROL1:
		case SINGLE_POSITION_CONTROL2:
		case INCRE_POSITION_CONTROL1:
		case INCRE_POSITION_CONTROL2:
			ret = motor_lk_read_state_2(data, frame, config);
			break;
		case READ_MOTOR_STATE3:
			ret = motor_lk_read_state_3(data, frame, config);
			break;
		case READ_BRAKE_STATE:
			ret = motor_lk_read_brake_state(data, frame);
			break;
		case READ_CONTROL_PARAM:
			ret = motor_lk_read_control_parameter(data, frame, config);
			break;
		case READ_ENCODER:
			ret = motor_lk_read_encoder(data, frame, config);
			break;
		case READ_MULTI_ENCODER:
			ret = motor_lk_read_multi_turn_encoder(data, frame, config);
			break;
		case READ_SINGLE_ENCODER:
			ret = motor_lk_read_single_turn_encoder(data, frame, config);
			break;
		case SET_ENCODER_ZERO:
			ret = motor_lk_set_encoder_zero(data, frame);
			break;
		case SET_ENCODER_SELF:
			ret = motor_lk_set_encoder_position(data, frame);
			break;
		default:
			LOG_WRN_RATELIMIT_RATE(1000, "Unknown LK response command: 0x%02x", frame->data[0]);
			ret = -EINVAL;
			break;
		}
	}
	if (ret != 0)
	{
		/* The parser (or unknown-command branch) reported the error.  Do not
		 * count an unrecognized or invalid response as a heartbeat. */
		k_spin_unlock(&data->lock, key);
		return;
	}
	if (!had_encoder && !encoder_frame) {
		data->motor_data.rx_data.valid_mask &= ~MOTOR_RX_VALID_ENCODER;
	}
	if (encoder_frame && motor_rx_has(&data->motor_data.rx_data, MOTOR_RX_VALID_ENCODER)) {
		if (had_encoder) {
			motor_lk_update_angle(config, data);
		} else {
			data->last_encoder = data->motor_data.rx_data.encoder;
		}
	}
	data->motor_data.heartbeat_status.is_alive = true;
	data->motor_data.heartbeat_status.heartbeat_timestamp = now;
	k_spin_unlock(&data->lock, key);
}
#endif

#if defined(CONFIG_CAN_TX_MANAGER)
static int motor_lk_can_tx_fillbuffer_handler(struct can_frame *frame, void *user_data)
{
	const struct device *motor_dev = (const struct device *)user_data;

	motor_lk_data_t *data = (motor_lk_data_t *)motor_dev->data; // 获取 motor 数据结构体指针
	const motor_lk_config_t *config = (const motor_lk_config_t *)motor_dev->config; // 获取 motor 配置结构体指针

	 // 加锁保护 motor_data
	switch(config->control_mode)
	{
		case MOTOR_LK_MODE_MULTI_TORQUE:
		{
			k_spinlock_key_t key = k_spin_lock(&data->lock);
			frame->dlc = 8;
			frame->flags = 0;
			int diff = config->rx_id & 0x0F;
			int off = (diff > 4) ? (diff - 4) : diff;
			int idx = 2 * (off - 1);
			memcpy(&frame->data[idx], &data->motor_data.tx_data[0], 2);
			k_spin_unlock(&data->lock, key);
			return 0;
		}
		case MOTOR_LK_MODE_SINGLE_CONTROL:
		{	k_spinlock_key_t key = k_spin_lock(&data->lock);
			memcpy(&frame->data[0], &data->motor_data.tx_data[0], 8);
			k_spin_unlock(&data->lock, key);
			return 0;
		}
		default:
		{	__ASSERT(false, "Invalid LK control mode");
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
static int motor_lk_can_register_motor(const struct device *dev)
{
	const motor_lk_config_t *config = dev->config;
	motor_lk_data_t *data = dev->data;

#if defined(CONFIG_CAN_RX_MANAGER)
	struct can_filter filter = {
		.id = config->rx_id,
		.mask = CAN_STD_ID_MASK,
		.flags = 0,
	};
	int rx_ret = can_rx_manager_register(config->rx_mgr, &filter, motor_lk_can_rx_handler,
					 (void *)dev);
	if (rx_ret < 0) {
		return rx_ret;
	}
#endif

#if defined(CONFIG_CAN_TX_MANAGER)
	int tx_ret = can_tx_manager_register(config->tx_mgr, config->tx_id, config->rx_id, 8, 0, data->tx_freq,
					 motor_lk_can_tx_fillbuffer_handler, (void *)dev);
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

/**
 * @brief 瓴控电机的心跳探测函数，只有在单电机控制模式下，主动发送心跳帧更新探测时间戳
 * 	  		在多电机控制模式下，直接等待接收回调更新心跳时间戳即可
 *
 * @param dev
 */
int motor_lk_can_heartbeat_probe(const struct device *dev)
{
	const motor_lk_config_t *config = dev->config;

	// uint64_t now_probe_tick = (uint64_t)k_uptime_get();

	// 当处于单电机的控制模式下，发送读取电机状态1
	if(config->control_mode != MOTOR_LK_MODE_MULTI_TORQUE)
	{
		struct can_frame hb_frame = {
			.dlc = 8,
			.flags = 0,
			.id = config->tx_id,
		};
		hb_frame.data[0] = 0x9c;
		return can_send(config->can_dev, &hb_frame, K_MSEC(20), NULL, NULL);
	}
	/* Multi-motor one-shot probing requires a merged frame, which the TX manager
	 * does not provide.  The normal feedback stream still updates heartbeat. */
	return -ENOTSUP;
}

/**
 * @brief 瓴控电机的心跳状态更新函数，供应用层/中间件调用以获取最新心跳状态.
 * 			注意，probe_tick的值可能是在心跳主动探测时更新，也可能是在发送填充中更新
 *
 * @param dev
 * @return int
 */
static int motor_lk_update_heartbeat_status(const struct device *dev)
{
	motor_lk_data_t *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	uint64_t last_tick = data->motor_data.heartbeat_status.heartbeat_timestamp;
	uint64_t current_tick = (uint64_t)k_uptime_get();
	bool timed_out = false;
	if (data->motor_data.heartbeat_status.is_alive &&
	    current_tick - last_tick > CONFIG_BLDCM_HEARTBEAT_OFFLINE_TIMEOUT_MS) {
		data->motor_data.heartbeat_status.is_alive = false;
		memset(&data->motor_data.rx_data, 0, sizeof(data->motor_data.rx_data));
		timed_out = true;
	}
	bool alive = data->motor_data.heartbeat_status.is_alive;
	k_spin_unlock(&data->lock, key);
	if (timed_out) {
		LOG_WRN("Motor %s offline: no feedback for %llu ms", dev->name,
			(unsigned long long)(current_tick - last_tick));
	}
	return alive;
}

/**
 * @brief 获取电机心跳状态接口，供应用层/中间件调用
 *
 * @param dev
 * @return int 1: alive, 0: not alive, <0: error code
 */
static int motor_lk_can_get_heartbeat_status(const struct device *dev)
{
    return motor_lk_update_heartbeat_status(dev);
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
static int motor_lk_can_get_rxdata(const struct device *dev, motor_rx_data_t *rx)
{
    motor_lk_data_t *data = dev->data;
    k_spinlock_key_t key = k_spin_lock(&data->lock);
    *rx = data->motor_data.rx_data;
    k_spin_unlock(&data->lock, key);
    return 0;
}

static const motor_config_t *motor_lk_get_config(const struct device *dev)
{
	const motor_lk_config_t *config = (const motor_lk_config_t *)dev->config;
	return &config->common;
}

static uint32_t motor_lk_get_capabilities(const struct device *dev)
{
	const motor_lk_config_t *config = (const motor_lk_config_t *)dev->config;
	if (config->motor_type != MOTOR_LK_TYPE_MG && config->motor_type != MOTOR_LK_TYPE_MF &&
	    config->motor_type != MOTOR_LK_TYPE_MH) {
		return 0U;
	}
	return config->control_mode == MOTOR_LK_MODE_SINGLE_CONTROL
		       ? MOTOR_CAP_SPEED | MOTOR_CAP_POSITION
		       : MOTOR_CAP_TORQUE;
}

static int motor_lk_set_torque(const struct device *dev, float torque)
{
	const motor_lk_config_t *config = dev->config;
	__ASSERT(isfinite(torque), "Invalid torque");
	if (config->control_mode != MOTOR_LK_MODE_MULTI_TORQUE ||
	    config->motor_type == MOTOR_LK_TYPE_MS) {
		return -ENOTSUP;
	}
	float current = torque / (config->torque_per_current_unit * config->common.gear_ratio);
	float limit = config->motor_type == MOTOR_LK_TYPE_MH ? (float)INT16_MAX : MGMF_CURRENT_MAX;
	return motor_lk_multi_torque_control(dev, (int16_t)lroundf(CLAMP(current, -limit, limit)));
}

static int motor_lk_set_speed(const struct device *dev, float speed)
{
	const motor_lk_config_t *config = (const motor_lk_config_t *)dev->config;
	__ASSERT(isfinite(speed), "Invalid speed");
	if (config->motor_type == MOTOR_LK_TYPE_MS || config->control_mode != MOTOR_LK_MODE_SINGLE_CONTROL) {
		return -ENOTSUP;
	}
	const float target_speed = speed * 6.0F;
	return single_speed_control(dev, CLAMP(target_speed, -32768.0F, 32767.0F), 0);
}

static int motor_lk_set_position(const struct device *dev, float position)
{
	const motor_lk_config_t *config = (const motor_lk_config_t *)dev->config;
	__ASSERT(isfinite(position), "Invalid position");
	if (config->motor_type == MOTOR_LK_TYPE_MS || config->control_mode != MOTOR_LK_MODE_SINGLE_CONTROL) {
		return -ENOTSUP;
	}
	return single_multi_turn_position_control_1(dev, position);
}

static void motor_lk_get_report(const struct device *dev, motor_report_t *report)
{
	const motor_lk_config_t *config = (const motor_lk_config_t *)dev->config;
	motor_lk_data_t *data = (motor_lk_data_t *)dev->data;
	memset(report, 0, sizeof(*report));
	if (motor_lk_can_get_heartbeat_status(dev) <= 0) {
		/* An empty valid mask tells the caller that offline feedback is unavailable. */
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
		report->speed = (float)rx->speed / 6.0F / config->common.gear_ratio;
		report->valid_mask |= MOTOR_REPORT_VALID_SPEED;
	}
	if (motor_rx_has(rx, MOTOR_RX_VALID_TORQUE_CURRENT) &&
	    config->motor_type != MOTOR_LK_TYPE_MS) {
		report->torque = (float)rx->iq * config->torque_per_current_unit *
				 config->common.gear_ratio;
		report->valid_mask |= MOTOR_REPORT_VALID_TORQUE;
	}
	if (motor_rx_has(rx, MOTOR_RX_TYPE_LK)) {
		report->temp = rx->specific_data.lk.temp;
		report->valid_mask |= MOTOR_REPORT_VALID_TEMPERATURE;
	}
}

static void motor_lk_get_status(const struct device *dev, motor_status_t *status)
{
	status->online = motor_lk_can_get_heartbeat_status(dev) > 0;
}

static const motor_lk_single_data_t *motor_lk_can_get_single_data(const struct device *dev)
{
	motor_lk_data_t *data = dev->data;

	return data->single_data;
}

const lk_special_api_t motor_lk_can_special_api = {
	.get_single_motor_data = motor_lk_can_get_single_data,
	.single_open_loop_control = motor_lk_single_open_loop_control,
	.single_torque_control = motor_lk_single_torque_control,
	.single_speed_control = motor_lk_single_speed_control,
	.single_multi_turn_position_control_1 = motor_lk_single_multi_turn_position_control_1,
	.single_multi_turn_position_control_2 = motor_lk_single_multi_turn_position_control_2,
	.single_single_turn_position_control_1 = motor_lk_single_single_turn_position_control_1,
	.single_single_turn_position_control_2 = motor_lk_single_single_turn_position_control_2,
	.single_incremental_position_control_1 = motor_lk_single_incremental_position_control_1,
	.single_incremental_position_control_2 = motor_lk_single_incremental_position_control_2,
	.multi_speed_control = motor_lk_multi_speed_control,
	.multi_position_control = motor_lk_multi_position_control,
	.multi_mixed_control = motor_lk_multi_mixed_control,
	.write_parameter_anglepid = motor_lk_writeparam_anglepid,
	.write_parameter_speedpid = motor_lk_writeparam_speedpid,
	.write_parameter_currentpid = motor_lk_writeparam_currentpid,
	.write_parameter_torquelimit = motor_lk_writeparam_torquelimit,
	.write_parameter_speedlimit = motor_lk_writeparam_speedlimit,
	.write_parameter_anglelimit = motor_lk_writeparam_anglelimit,
	.write_parameter_currentramp = motor_lk_writeparam_currentramp,
	.write_parameter_speedramp = motor_lk_writeparam_speedramp,
};


const motor_driver_api_t motor_lk_can_api = {
    .set_torque_current = motor_lk_multi_torque_control,
    .is_online = motor_lk_can_get_heartbeat_status,
    .get_rx_data = motor_lk_can_get_rxdata,
	.clear_error = motor_lk_clearerror,
	.disable = motor_lk_disable,
	.enable = motor_lk_enable,
	.stop = motor_lk_stop,
	.get_config = motor_lk_get_config,
	.get_capabilities = motor_lk_get_capabilities,
	.set_torque = motor_lk_set_torque,
	.set_speed = motor_lk_set_speed,
	.set_position = motor_lk_set_position,
	.get_report = motor_lk_get_report,
	.get_status = motor_lk_get_status,
	.lk_api = &motor_lk_can_special_api,
};

/**
 * @brief lk电机实例的初始化
 *
 * @param dev
 * @return int
 */
static int motor_lk_can_init(const struct device *dev)
{
	const motor_lk_config_t *config = dev->config;
	motor_lk_data_t *data = dev->data;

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

	int ret = motor_lk_can_register_motor(dev);
	if (ret < 0) {
		return ret;
	}

#if defined(CONFIG_BLDCM_HEARTBEAT_AUTOCHECK)
	data->dev_self = dev;
	k_work_init_delayable(&data->hb_work, motor_lk_hb_work_handler);
	ret = k_work_schedule(&data->hb_work, K_MSEC(CONFIG_BLDCM_HEARTBEAT_POLL_PERIOD_MS));
	if (ret < 0) {
		LOG_ERR("Failed to schedule heartbeat check: %d", ret);
	}
#endif

	return 0;
}

/* ---------- Devicetree helpers ---------- */

/* 获取 control-mode enum 的索引；未配置则返回 -1 */
#define MOTOR_LK_CONTROL_MODE(inst) DT_INST_ENUM_IDX(inst, control_mode)

#define MOTOR_LK_TYPE(inst) DT_INST_ENUM_IDX(inst, motor_type)

#define MOTOR_LK_CURRENT_LIMIT(inst) \
	(MOTOR_LK_TYPE(inst) == MOTOR_LK_TYPE_MS ? 0.0F : \
	 (MOTOR_LK_TYPE(inst) == MOTOR_LK_TYPE_MH ? (float)INT16_MAX : (float)MGMF_CURRENT_MAX))

#define MOTOR_LK_DEFINE(inst)                                                                     \
	IF_ENABLED(CONFIG_CAN_RX_MANAGER, (BUILD_ASSERT(CONFIG_BLDCM_INIT_PRIORITY > CONFIG_CAN_RX_MANAGER_INIT_PRIORITY, "RX manager must initialize first");)) \
	IF_ENABLED(CONFIG_CAN_TX_MANAGER, (BUILD_ASSERT(CONFIG_BLDCM_INIT_PRIORITY > CONFIG_CAN_TX_MANAGER_INIT_PRIORITY, "TX manager must initialize first");)) \
	BUILD_ASSERT(DT_INST_PROP(inst, encoder_cpr) > 0 && DT_INST_PROP(inst, encoder_cpr) <= UINT16_MAX, "Invalid encoder CPR"); \
	BUILD_ASSERT(DT_INST_PROP(inst, gear_ratio) > 0 && DT_INST_PROP(inst, gear_ratio) <= UINT8_MAX, "Invalid gear ratio"); \
	BUILD_ASSERT(DT_INST_PROP(inst, torque_per_current_unit_micro_nm) > 0, "Invalid torque/current coefficient"); \
	BUILD_ASSERT(DT_INST_PROP(inst, rx_id) >= 0 && DT_INST_PROP(inst, rx_id) <= CAN_STD_ID_MASK, "Invalid RX ID"); \
	BUILD_ASSERT(DT_INST_PROP(inst, tx_id) >= 0 && DT_INST_PROP(inst, tx_id) <= CAN_STD_ID_MASK, "Invalid TX ID"); \
	BUILD_ASSERT(DT_INST_PROP(inst, tx_freq) >= 0 && DT_INST_PROP(inst, tx_freq) <= UINT16_MAX, "Invalid TX frequency"); \
	BUILD_ASSERT(MOTOR_LK_TYPE(inst) != MOTOR_LK_TYPE_UNKNOWN, "Invalid motor type"); \
	BUILD_ASSERT(MOTOR_LK_CONTROL_MODE(inst) != MOTOR_LK_MODE_MULTI_TORQUE || ((DT_INST_PROP(inst, rx_id) & 15) >= 1 && (DT_INST_PROP(inst, rx_id) & 15) <= 8), "Invalid multi-torque RX ID"); \
	static motor_lk_single_data_t motor_lk_single_data_##inst = {                               \
	};                                                                                         \
	static const motor_lk_config_t motor_lk_cfg_##inst = {                                   \
		.common = {                                                                             \
			.encoder_cpr = (uint16_t)DT_INST_PROP(inst, encoder_cpr), \
			.gear_ratio = (uint8_t)DT_INST_PROP(inst, gear_ratio),                              \
			.position_min = INT32_MIN / (100.0 * DT_INST_PROP(inst, gear_ratio)), \
			.position_max = INT32_MAX / (100.0 * DT_INST_PROP(inst, gear_ratio)), \
			.speed_min = -32768.0F / 6.0F, .speed_max = 32767.0F / 6.0F, \
			.torque_max = MOTOR_LK_CURRENT_LIMIT(inst) * (float)DT_INST_PROP(inst, torque_per_current_unit_micro_nm) / 1000000.0F * (float)DT_INST_PROP(inst, gear_ratio), \
			.torque_min = -MOTOR_LK_CURRENT_LIMIT(inst) * (float)DT_INST_PROP(inst, torque_per_current_unit_micro_nm) / 1000000.0F * (float)DT_INST_PROP(inst, gear_ratio), \
		},                                                                                     \
		.tx_id = (uint16_t)DT_INST_PROP(inst, tx_id),                                      \
		.rx_id = (uint16_t)DT_INST_PROP(inst, rx_id),                                      \
		.motor_label = DT_INST_PROP(inst, label),                                          \
		.motor_type = (motor_lk_type_t)MOTOR_LK_TYPE(inst),                               \
		.control_mode = (motor_lk_control_mode_t)MOTOR_LK_CONTROL_MODE(inst),             \
		.torque_per_current_unit = (float)DT_INST_PROP(inst, torque_per_current_unit_micro_nm) / 1000000.0F, \
		.can_dev = DEVICE_DT_GET(DT_INST_PHANDLE(inst, can_bus)),                          \
		IF_ENABLED(CONFIG_CAN_RX_MANAGER, ( \
            .rx_mgr = DEVICE_DT_GET(DT_INST_PHANDLE(inst, rx_manager)), \
	        )) \
		IF_ENABLED(CONFIG_CAN_TX_MANAGER, ( \
            .tx_mgr = DEVICE_DT_GET(DT_INST_PHANDLE(inst, tx_manager)), \
	        )) \
	};                                                                                         \
	static motor_lk_data_t motor_lk_data_##inst = {                                          \
		.single_data = (DT_INST_ENUM_IDX(inst, control_mode) == 0) ? NULL :                  \
				   &motor_lk_single_data_##inst,                                              \
		.tx_freq = (uint16_t)DT_INST_PROP(inst, tx_freq),                                    \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(inst, motor_lk_can_init, NULL, &motor_lk_data_##inst,              \
			      &motor_lk_cfg_##inst, POST_KERNEL, CONFIG_BLDCM_INIT_PRIORITY,      \
			      &motor_lk_can_api);

#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)
DT_INST_FOREACH_STATUS_OKAY(MOTOR_LK_DEFINE)
#endif

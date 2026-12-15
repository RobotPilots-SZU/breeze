/*
 * Copyright (c) 2025 RobotPilots-SZU
 * SPDX-License-Identifier: Apache-2.0
 * author: Sassinak
 */

#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT rp_lk_can_motor

#include "lk_protocol.h"
#include "angle_sample.h"
#include <zephyr/sys/util_macro.h>
#include <drivers/bldcm/bldcm.h>
#include <math.h>
#include <string.h>
#include <stddef.h>
#include <zephyr/devicetree.h>
#include <zephyr/sys/slist.h>


static bool motor_lk_update_heartbeat_status(const struct device *dev);

/** @brief 按最短跨圈差累计输出轴角度，要求相邻样本间电机位移不超过半圈。 */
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

#if defined(CONFIG_BLDCM_HEARTBEAT_AUTOCHECK)
/** @brief 检查反馈超时并重新安排下一次检查。 */
static void motor_lk_hb_work_handler(struct k_work *work)
{
	struct k_work_delayable *dwork =
		k_work_delayable_from_work(work); // 获取 k_work_delayable 指针
	motor_lk_data_t *data =
		CONTAINER_OF(dwork, motor_lk_data_t, hb_work); // 获取 motor_lk_data_t 指针

	/* The return value is the current online state; the update is the purpose here. */
	(void)motor_lk_update_heartbeat_status(data->dev_self);
	int ret = k_work_schedule(&data->hb_work, K_MSEC(CONFIG_BLDCM_HEARTBEAT_POLL_PERIOD_MS));
	__ASSERT(ret >= 0, "Failed to reschedule heartbeat check: %d", ret);
	ARG_UNUSED(ret);
}
#endif

#if defined(CONFIG_CAN_RX_MANAGER)
/** @brief 判断回复命令字是否与节点配置的广播帧类型匹配。 */
static bool motor_lk_broadcast_reply_matches(const motor_lk_config_t *config, uint8_t command)
{
	switch (config->tx_id) {
	case TORQUE_CONTROL:
		return command == CLOSED_LOOP_CONTROL ||
		       (config->motor_type == MOTOR_LK_TYPE_MS && command == OPEN_LOOP_CONTROL);
	case SPEED_CONTROL:
		return command == CLOSED_SPEED_CONTROL;
	case POSITION_CONTROL:
		return command == MULTI_POSITION_CONTROL1;
	case MIX_CONTROL:
		return motor_lk_is_mixed_command(command);
	default:
		return false;
	}
}

/**
 * @brief 校验并解析单电机或广播回复，广播回复沿用对应的单电机布局。
 * @param frame 接收管理器按反馈 ID 分发的 CAN 帧。
 * @param user_data 对应的瓴控电机设备。
 */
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
	const uint8_t command = frame->data[0];
	if (config->control_mode == MOTOR_LK_MODE_MULTI_TORQUE &&
	    !motor_lk_broadcast_reply_matches(config, command)) {
		return;
	}
	bool encoder_frame = command == READ_MOTOR_STATE2 ||
		(command >= OPEN_LOOP_CONTROL && command <= INCRE_POSITION_CONTROL2);
	if (encoder_frame &&
	    ((uint16_t)frame->data[6] | ((uint16_t)frame->data[7] << 8)) >= config->common.encoder_cpr)
	{
		/* An out-of-range encoder cannot contribute to angle or heartbeat. */
		return;
	}

	k_spinlock_key_t key = k_spin_lock(&data->lock); // 加锁保护 motor_data
	uint64_t now = (uint64_t)k_uptime_get();
    if (now - data->motor_data.heartbeat_status.heartbeat_timestamp > CONFIG_BLDCM_HEARTBEAT_OFFLINE_TIMEOUT_MS) {
        data->motor_data.rx_data.valid_mask = 0;
    }
	int ret = 0;
	if (config->control_mode == MOTOR_LK_MODE_SINGLE_CONTROL) {
		__ASSERT(data->single_data != NULL, "Missing LK single-motor data");
	}
	switch (command) {
	case READ_MOTOR_STATE1:
	case CLEAR_MOTOR_ERROR:
		motor_lk_read_state_1(data, frame);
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
		motor_lk_read_state_2(data, frame, config);
		break;
	case READ_MOTOR_STATE3:
		ret = motor_lk_read_state_3(data, frame, config);
		break;
	case READ_BRAKE_STATE:
		motor_lk_read_brake_state(data, frame);
		break;
	case READ_CONTROL_PARAM:
		ret = motor_lk_read_control_parameter(data, frame);
		break;
	case READ_ENCODER:
		motor_lk_read_encoder(data, frame);
		break;
	case READ_MULTI_ENCODER:
		motor_lk_read_multi_turn_encoder(data, frame);
		break;
	case READ_SINGLE_ENCODER:
		motor_lk_read_single_turn_encoder(data, frame);
		break;
	case SET_ENCODER_ZERO:
		motor_lk_set_encoder_zero(data, frame);
		break;
	case SET_ENCODER_SELF:
	case DISABLE_MOTOR:
	case ENABLE_MOTOR:
	case STOP_MOTOR:
		/* These replies echo the command without telemetry. */
		break;
	default:
		ret = -EINVAL;
		break;
	}
	if (ret != 0)
	{
		/* Unrecognized or invalid replies do not establish a heartbeat. */
		k_spin_unlock(&data->lock, key);
		return;
	}
	if (encoder_frame && motor_rx_has(&data->motor_data.rx_data, MOTOR_RX_VALID_ENCODER)) {
        if (motor_angle_sample_update(&data->motor_data.angle_sample, now, data->encoder_reset)) {
			motor_lk_update_angle(config, data);
		} else {
			data->last_encoder = data->motor_data.rx_data.encoder;
		}
        data->encoder_reset = false;
    } else if (command == SET_ENCODER_ZERO || command == SET_ENCODER_SELF) {
        data->encoder_reset = true;
        data->motor_data.rx_data.valid_mask &= ~(MOTOR_RX_VALID_ENCODER | MOTOR_RX_VALID_SPEED);
	}
	data->motor_data.heartbeat_status.is_alive = true;
	data->motor_data.heartbeat_status.heartbeat_timestamp = now;
	k_spin_unlock(&data->lock, key);
}
#endif

#if defined(CONFIG_CAN_TX_MANAGER)
/** @brief 复制单电机载荷，或填入共享广播帧中对应节点的两字节槽位。 */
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
			const unsigned int idx = 2U * (config->rx_id - 0x141U);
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
 * @brief 按配置的接收 ID 注册过滤器，按发送 ID 注册控制帧填充回调。
 * @param dev 瓴控电机设备。
 * @return 成功为 0，失败为负错误码。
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
		__ASSERT(rollback_ret >= 0, "RX registration rollback failed: %d", rollback_ret);
		ARG_UNUSED(rollback_ret);
#endif
		return tx_ret;
	}
#endif
	ARG_UNUSED(config);
	ARG_UNUSED(data);
	return 0;
}

/**
 * @brief 在单电机模式下请求状态 2（0x9C），有效回复到达后才刷新心跳。
 * @param dev 瓴控电机设备。
 * @return CAN 发送结果，广播模式返回 -ENOTSUP。
 */
int motor_lk_can_heartbeat_probe(const struct device *dev)
{
	const motor_lk_config_t *config = motor_lk_config(dev);

	if(config->control_mode != MOTOR_LK_MODE_MULTI_TORQUE)
	{
		struct can_frame hb_frame = {
			.dlc = 8,
			.flags = 0,
			.id = config->tx_id,
		};
		hb_frame.data[0] = READ_MOTOR_STATE2;
		return can_send(config->can_dev, &hb_frame, K_MSEC(20), NULL, NULL);
	}
	/* Multi-motor one-shot probing requires a merged frame, which the TX manager
	 * does not provide.  The normal feedback stream still updates heartbeat. */
	return -ENOTSUP;
}

/**
 * @brief 检查有效回复是否超时，超时后使原始反馈缓存失效。
 *
 * @param dev 瓴控电机设备。
 * @return Whether the motor is online.
 */
static bool motor_lk_update_heartbeat_status(const struct device *dev)
{
	motor_lk_data_t *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	uint64_t last_tick = data->motor_data.heartbeat_status.heartbeat_timestamp;
	uint64_t current_tick = (uint64_t)k_uptime_get();
	if (data->motor_data.heartbeat_status.is_alive &&
	    current_tick - last_tick > CONFIG_BLDCM_HEARTBEAT_OFFLINE_TIMEOUT_MS) {
		/* The application sees the timeout through is_online/get_status. */
		data->motor_data.heartbeat_status.is_alive = false;
		memset(&data->motor_data.rx_data, 0, sizeof(data->motor_data.rx_data));
	}
	bool alive = data->motor_data.heartbeat_status.is_alive;
	k_spin_unlock(&data->lock, key);
	return alive;
}

/**
 * @brief 获取电机心跳状态接口，供应用层/中间件调用
 *
 * @param dev 瓴控电机设备。
 * @return 在线为 1，离线为 0。
 */
static int motor_lk_can_get_heartbeat_status(const struct device *dev)
{
    return motor_lk_update_heartbeat_status(dev);
}


/**
 * @brief 在锁内复制最近的原始反馈快照。
 * @param dev 瓴控电机设备。
 * @param[out] rx 调用者提供的快照缓冲区。
 * @return 0。字段可用性由快照的有效位指示。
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
	if (config->control_mode == MOTOR_LK_MODE_SINGLE_CONTROL) {
		return MOTOR_CAP_SPEED | MOTOR_CAP_POSITION;
	}
	return config->tx_id == TORQUE_CONTROL ? MOTOR_CAP_TORQUE : 0U;
}

/** @brief 将输出轴扭矩（N·m）转换为广播电流给定，使用设备树配置的换算系数。 */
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

/** @brief 将输出轴角速度（degree/s）换算为单电机速度给定（°/s）。 */
static int motor_lk_set_speed(const struct device *dev, float speed)
{
	const motor_lk_config_t *config = (const motor_lk_config_t *)dev->config;
	__ASSERT(isfinite(speed), "Invalid speed");
	if (config->motor_type == MOTOR_LK_TYPE_MS || config->control_mode != MOTOR_LK_MODE_SINGLE_CONTROL) {
		return -ENOTSUP;
	}
	const float target_speed = CLAMP(speed, config->common.speed_min, config->common.speed_max);
	return motor_lk_single_speed_control(dev, CLAMP(target_speed, -32768.0F, 32767.0F), 0);
}

/** @brief 缓存单电机多圈绝对位置给定，入参为输出轴角度（degree）。 */
static int motor_lk_set_position(const struct device *dev, float position)
{
	const motor_lk_config_t *config = (const motor_lk_config_t *)dev->config;
	__ASSERT(isfinite(position), "Invalid position");
	if (config->motor_type == MOTOR_LK_TYPE_MS || config->control_mode != MOTOR_LK_MODE_SINGLE_CONTROL) {
		return -ENOTSUP;
	}
	motor_lk_single_multi_turn_position_control_1(
		dev, CLAMP(position, config->common.position_min, config->common.position_max));
	return 0;
}

/** @brief 报告输出轴角度（degree）、角速度（degree/s）、可换算扭矩（N·m）和温度（°C）。 */
static void motor_lk_get_report(const struct device *dev, motor_report_t *report)
{
	const motor_lk_config_t *config = (const motor_lk_config_t *)dev->config;
	motor_lk_data_t *data = (motor_lk_data_t *)dev->data;
	memset(report, 0, sizeof(*report));
	if (!motor_lk_update_heartbeat_status(dev)) {
		/* An empty valid mask tells the caller that offline feedback is unavailable. */
		return;
	}
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	const motor_rx_data_t rx_snapshot = data->motor_data.rx_data;
	report->angle = data->accumulated_angle;
    report->angle_sample = data->motor_data.angle_sample;
    bool fresh = !data->encoder_reset && motor_angle_sample_fresh(&report->angle_sample, k_uptime_get());
    if (fresh) {
        report->native_angle = data->last_encoder * config->common.encoder_period_deg / config->common.encoder_cpr;
        report->speed = (float)rx_snapshot.speed / config->common.gear_ratio;
        report->valid_mask |= MOTOR_REPORT_VALID_ANGLE | MOTOR_REPORT_VALID_SPEED;
    }
	k_spin_unlock(&data->lock, key);
	const motor_rx_data_t *rx = &rx_snapshot;
    if (fresh && motor_rx_has(rx, MOTOR_RX_VALID_TORQUE_CURRENT) &&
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
	status->online = motor_lk_update_heartbeat_status(dev);
}

const motor_lk_single_data_t *motor_lk_get_single_data(const struct device *dev)
{
	__ASSERT(dev != NULL && dev->api == &motor_lk_can_api, "Expected an LK motor device");
	motor_lk_data_t *data = dev->data;

	return data->single_data;
}

int motor_lk_set_current_raw(const struct device *dev, int16_t current)
{
	const motor_lk_config_t *config = dev->config;
	if (config->motor_type == MOTOR_LK_TYPE_MS) {
		return -ENOTSUP;
	}
	return motor_lk_multi_torque_control(dev, current);
}

const motor_driver_api_t motor_lk_can_api = {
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
};

/**
 * @brief 启动 CAN、注册收发回调，并在启用自动心跳检查时安排超时检查。
 * @param dev 瓴控电机设备。
 * @return 成功为 0，失败为负错误码。
 */
static int motor_lk_can_init(const struct device *dev)
{
	const motor_lk_config_t *config = dev->config;

	__ASSERT(device_is_ready(config->can_dev), "CAN device not ready");

	int start_ret = can_start(config->can_dev);
	if ((start_ret < 0) && (start_ret != -EALREADY)) {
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
	motor_lk_data_t *data = dev->data;
	data->dev_self = dev;
	k_work_init_delayable(&data->hb_work, motor_lk_hb_work_handler);
	ret = k_work_schedule(&data->hb_work, K_MSEC(CONFIG_BLDCM_HEARTBEAT_POLL_PERIOD_MS));
	__ASSERT(ret >= 0, "Failed to schedule heartbeat check: %d", ret);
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
	MOTOR_DT_GEAR_RATIO_ASSERT(inst); \
	BUILD_ASSERT(DT_INST_PROP(inst, torque_per_current_unit) > 0, "Invalid torque/current coefficient"); \
	BUILD_ASSERT(DT_INST_PROP(inst, rx_id) >= 0 && DT_INST_PROP(inst, rx_id) <= CAN_STD_ID_MASK, "Invalid RX ID"); \
	BUILD_ASSERT(DT_INST_PROP(inst, tx_id) >= 0 && DT_INST_PROP(inst, tx_id) <= CAN_STD_ID_MASK, "Invalid TX ID"); \
	BUILD_ASSERT(DT_INST_PROP(inst, tx_freq) >= 0 && DT_INST_PROP(inst, tx_freq) <= UINT16_MAX, "Invalid TX frequency"); \
	BUILD_ASSERT(MOTOR_LK_TYPE(inst) != MOTOR_LK_TYPE_UNKNOWN, "Invalid motor type"); \
	BUILD_ASSERT(MOTOR_LK_CONTROL_MODE(inst) != MOTOR_LK_MODE_MULTI_TORQUE || (DT_INST_PROP(inst, rx_id) >= 0x141 && DT_INST_PROP(inst, rx_id) <= 0x144), "Invalid LK broadcast RX ID"); \
	static motor_lk_single_data_t motor_lk_single_data_##inst = {                               \
	};                                                                                         \
	static const motor_lk_config_t motor_lk_cfg_##inst = {                                   \
		.common = {                                                                             \
			.encoder_cpr = (uint16_t)DT_INST_PROP(inst, encoder_cpr), \
			.gear_ratio = MOTOR_DT_GEAR_RATIO(inst),                              \
			.position_min = (float)INT32_MIN / (100.0F * MOTOR_DT_GEAR_RATIO(inst)), \
            .position_command.kind = MOTOR_LK_CONTROL_MODE(inst) == MOTOR_LK_MODE_SINGLE_CONTROL && \
                MOTOR_LK_TYPE(inst) != MOTOR_LK_TYPE_MS ? MOTOR_POSITION_LINEAR : MOTOR_POSITION_UNAVAILABLE, \
            .angle_reference = MOTOR_ANGLE_FROM_FIRST_SAMPLE, \
            .encoder_period_deg = 360.0F / MOTOR_DT_GEAR_RATIO(inst), \
			.position_max = (float)INT32_MAX / (100.0F * MOTOR_DT_GEAR_RATIO(inst)), \
			.speed_min = -32768.0F / MOTOR_DT_GEAR_RATIO(inst), .speed_max = 32767.0F / MOTOR_DT_GEAR_RATIO(inst), \
			.torque_max = MOTOR_LK_CURRENT_LIMIT(inst) * (float)DT_INST_PROP(inst, torque_per_current_unit) / 1000000.0F * MOTOR_DT_GEAR_RATIO(inst), \
			.torque_min = -MOTOR_LK_CURRENT_LIMIT(inst) * (float)DT_INST_PROP(inst, torque_per_current_unit) / 1000000.0F * MOTOR_DT_GEAR_RATIO(inst), \
		},                                                                                     \
		.tx_id = (uint16_t)DT_INST_PROP(inst, tx_id),                                      \
		.rx_id = (uint16_t)DT_INST_PROP(inst, rx_id),                                      \
		.motor_label = DT_INST_PROP(inst, label),                                          \
		.motor_type = (motor_lk_type_t)MOTOR_LK_TYPE(inst),                               \
		.control_mode = (motor_lk_control_mode_t)MOTOR_LK_CONTROL_MODE(inst),             \
		.torque_per_current_unit = (float)DT_INST_PROP(inst, torque_per_current_unit) / 1000000.0F, \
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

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


int motor_lk_update_heartbeat_status(const struct device *dev);
int motor_lk_can_heartbeat_probe(const struct device *dev);

static void motor_lk_update_angle(const motor_lk_config_t *config, motor_lk_data_t *data)
{
	const motor_rx_data_t *rx = &data->motor_data.rx_data;
	const uint16_t bound = config->common.encoder_cpr;
	if (!motor_rx_has(rx, MOTOR_RX_VALID_ENCODER) || bound == 0U ||
	    config->common.gear_ratio == 0U) {
		return;
	}
	const uint16_t encoder = (uint16_t)rx->encoder;
	if (!data->encoder_initialized) {
		data->last_encoder = encoder;
		data->encoder_initialized = true;
		return;
	}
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

	if (data->dev_self != NULL) {
		// (void)motor_lk_can_heartbeat_probe(data->dev_self);
		(void)motor_lk_update_heartbeat_status(data->dev_self);
		(void)k_work_schedule(
			&data->hb_work,
			K_MSEC(CONFIG_BLDCM_HEARTBEAT_POLL_PERIOD_MS)); // 重新调度下一次心跳检测
	}
}
#endif

#if defined(CONFIG_CAN_RX_MANAGER)
// 修正回调类型，参数加const
static void motor_lk_can_rx_handler(const struct can_frame *frame, void *user_data)
{
	const struct device *motor_dev = (const struct device *)user_data;
	if ((motor_dev == NULL) || (frame == NULL)) {
		LOG_ERR("[lk_motor_err] rx handle Invalid arguments");
		return;
	}
	motor_lk_data_t *data = (motor_lk_data_t *)motor_dev->data; // 获取 motor 数据结构体指针
	const motor_lk_config_t *config =
		(const motor_lk_config_t *)motor_dev->config; // 获取 motor 配置结构体指针
	if (config == NULL || data == NULL) {
		LOG_ERR("[lk_motor_err] data and config struct is NULL");
		return;
	}

	if ((frame->flags & CAN_FRAME_RTR) != 0U) {
		LOG_ERR("[lk_motor_err] RTR frame received");
		return;
	}

	k_spinlock_key_t key = k_spin_lock(&data->lock); // 加锁保护 motor_data
	data->motor_data.heartbeat_status.is_alive = true;
	/* 解析 CAN 帧数据 */
	if (config->control_mode == MOTOR_LK_MODE_MULTI_TORQUE) // 处于多电机控制模式
	{
		int ret = motor_lk_multicontrol_iq(data, frame);
		if (ret != 0) {
			LOG_WRN("[lk_motor_err] Failed to handle multicontrol frame");
		}
	} else // 处于单电机控制模式
	{
		int cmd_id = frame->data[0];
		switch (cmd_id) {
		case READ_MOTOR_STATE1:
		case CLEAR_MOTOR_ERROR: {
			int ret = motor_lk_read_state_1(data, frame);
			if (ret != 0) {
				LOG_WRN("[lk_motor_err] Failed to handle readstate1 frame");
			}
			break;
		}
		case READ_MOTOR_STATE2:
		case OPEN_LOOP_CONTROL:
		case CLOSED_LOOP_CONTROL:
		case CLOSED_SPEED_CONTROL:
		case MULTI_POSITION_CONTROL1:
		case MULTI_POSITION_CONTROL2:
		case SINGLE_POSITION_CONTROL1:
		case SINGLE_POSITION_CONTROL2:
		case INCRE_POSITION_CONTROL1:
		case INCRE_POSITION_CONTROL2: {
			int ret = motor_lk_read_state_2(data, frame, config);
			if (ret != 0) {
				LOG_WRN("[lk_motor_err] Failed to handle readstate2 frame");
			}
			break;
		}
		case READ_MOTOR_STATE3: {
			int ret = motor_lk_read_state_3(data, frame, config);
			if (ret != 0) {
				LOG_WRN("[lk_motor_err] Failed to handle readstate3 frame");
			}
			break;
		}
		case READ_BRAKE_STATE: {
			int ret = motor_lk_read_brake_state(data, frame);
			if (ret != 0) {
				LOG_WRN("[lk_motor_err] Failed to handle readbrakestate frame");
			}
			break;
		}
		case READ_CONTROL_PARAM: {
			int ret = motor_lk_read_control_parameter(data, frame, config);
			if (ret != 0) {
				LOG_WRN("[lk_motor_err] Failed to handle readcontrolparams frame");
			}
			break;
		}
		case READ_ENCODER: {
			int ret = motor_lk_read_encoder(data, frame, config);
			if (ret != 0) {
				LOG_WRN("[lk_motor_err] Failed to handle readencoder frame");
			}
			break;
		}
		case READ_MULTI_ENCODER: {
			int ret = motor_lk_read_multi_turn_encoder(data, frame, config);
			if (ret != 0) {
				LOG_WRN("[lk_motor_err] Failed to handle readmultiencoder frame");
			}
			break;
		}
		case READ_SINGLE_ENCODER: {
			int ret = motor_lk_read_single_turn_encoder(data, frame, config);
			if (ret != 0) {
				LOG_WRN("[lk_motor_err] Failed to handle readsingleencoder frame");
			}
			break;
		}
		case SET_ENCODER_ZERO: {
			int ret = motor_lk_set_encoder_zero(data, frame);
			if (ret != 0) {
				LOG_WRN("[lk_motor_err] Failed to handle setencoderzero frame");
			}
			break;
		}
		case SET_ENCODER_SELF: {
			int ret = motor_lk_set_encoder_position(data, frame);
			if (ret != 0) {
				LOG_WRN("[lk_motor_err] Failed to handle setencoderself frame");
			}
			break;
		}
		}
	}
	motor_lk_update_angle(config, data);
	data->motor_data.heartbeat_status.heartbeat_timestamp = (uint64_t)k_uptime_get();
	k_spin_unlock(&data->lock, key);
}
#endif

#if defined(CONFIG_CAN_TX_MANAGER)
static int motor_lk_can_tx_fillbuffer_handler(struct can_frame *frame, void *user_data)
{
	const struct device *motor_dev = (const struct device *)user_data;
	if ((motor_dev == NULL) || (frame == NULL)) {
		LOG_ERR("[lk_motor_err] tx fillbuffer handle Invalid arguments");
		return -EINVAL;
	}

	motor_lk_data_t *data = (motor_lk_data_t *)motor_dev->data; // 获取 motor 数据结构体指针
	const motor_lk_config_t *config = (const motor_lk_config_t *)motor_dev->config; // 获取 motor 配置结构体指针
	if (config == NULL || data == NULL || frame == NULL) {
		LOG_ERR("[lk_motor_err] data and config struct is NULL");
		return -EINVAL;
	}

	 // 加锁保护 motor_data
	switch(config->control_mode)
	{
		case MOTOR_LK_MODE_MULTI_TORQUE:
		{
			k_spinlock_key_t key = k_spin_lock(&data->lock);
			frame->dlc = 8;
			frame->flags = 0;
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
		case MOTOR_LK_MODE_SINGLE_CONTROL:
		{	k_spinlock_key_t key = k_spin_lock(&data->lock);
			memcpy(&frame->data[0], &data->motor_data.tx_data[0], 8);
			k_spin_unlock(&data->lock, key);
			return 0;
		}
		default:
		{	LOG_ERR("[lk_motor_err] tx handle invalid control mode: %d", config->control_mode);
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

	if ((config == NULL) || (data == NULL)) {
		LOG_ERR("[lk_motor_err] register Invalid arguments");
		return -EINVAL;
	}

	if (!device_is_ready(config->can_dev)) {
		LOG_ERR("[lk_motor_err] CAN device not ready");
		return -ENODEV;
	}

	if (data->registered) {
		LOG_WRN("[lk_motor_err] motor already registered,please check your code");
		return -EALREADY;
	}
#if defined(CONFIG_CAN_RX_MANAGER)
	if ((config->rx_mgr == NULL) || !device_is_ready(config->rx_mgr)) {
		LOG_ERR("[lk_motor_err] RX manager not ready");
		return -ENODEV;
	}
#endif
#if defined(CONFIG_CAN_TX_MANAGER)
	if ((config->tx_mgr == NULL) || !device_is_ready(config->tx_mgr)) {
		LOG_ERR("[lk_motor_err] TX manager not ready");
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
	rx_ret = can_rx_manager_register(config->rx_mgr, &filter, motor_lk_can_rx_handler,
					 (void *)dev);
	if (rx_ret < 0) {
		LOG_ERR("[lk_motor_err] Failed to register motor on RxManager: %d", rx_ret);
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
					 motor_lk_can_tx_fillbuffer_handler, (void *)dev);
	if (tx_ret < 0) {
		LOG_ERR("[lk_motor_err] Failed to register CAN TX filter: %d", tx_ret);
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
	data->motor_data.interface_ptr = (void *)config;
	data->motor_data.rx_data.valid_mask = 0U;
	data->motor_data.heartbeat_status.is_alive = false;
	data->motor_data.heartbeat_status.heartbeat_timestamp = 0;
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
	if (dev == NULL) {
		LOG_ERR("[lk_motor_err] heartbeat probe Invalid arguments");
		return -EINVAL;
	}

	motor_lk_data_t *data = dev->data;
	if (data == NULL) {
		LOG_ERR("[lk_motor_err] heartbeat probe data NULL");
		return -EINVAL;
	}

	const motor_lk_config_t *config = (const motor_lk_config_t *)data->motor_data.interface_ptr;
	if (config == NULL) {
		LOG_ERR("[lk_motor_err] heartbeat probe config NULL");
		return -EINVAL;
	}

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
		int ret = can_send(config->can_dev, &hb_frame, K_MSEC(20), NULL, NULL);
		if (ret != 0) {
			LOG_ERR("[lk_motor_err] heartbeat probe send failed");
		}
		else{
			k_spinlock_key_t key = k_spin_lock(&data->lock);
			// data->motor_data.heartbeat_status.probe_tick = now_probe_tick;
			k_spin_unlock(&data->lock, key);
		}
	}
	// TODO: 多电机下没有实现这种主动探测心跳，1. 混合命令没有验证 2. 发送管理器目前不支持只发一次报文帧的多电机合并
	return 0;
}

/**
 * @brief 瓴控电机的心跳状态更新函数，供应用层/中间件调用以获取最新心跳状态.
 * 			注意，probe_tick的值可能是在心跳主动探测时更新，也可能是在发送填充中更新
 *
 * @param dev
 * @return int
 */
int motor_lk_update_heartbeat_status(const struct device *dev)
{
	if (dev == NULL) {
		LOG_ERR("[lk_motor_err] update heartbeat Invalid arguments");
		return -EINVAL;
	}

	motor_lk_data_t *data = dev->data;
	if (data == NULL) {
		LOG_ERR("[lk_motor_err] update heartbeat data NULL");
		return -EINVAL;
	}
	uint64_t elapsed = 0;
	const motor_lk_config_t *config = (const motor_lk_config_t *)data->motor_data.interface_ptr;

	k_spinlock_key_t key = k_spin_lock(&data->lock);
	uint64_t last_tick = data->motor_data.heartbeat_status.heartbeat_timestamp;
	// uint64_t probe_tick = data->motor_data.heartbeat_status.probe_tick;
	uint64_t current_tick = (uint64_t)k_uptime_get();
	bool prev_alive = data->motor_data.heartbeat_status.is_alive;

	/* 尚未收到过任何帧时，每隔 1s 告警一次，避免静默失败。 */
	if (last_tick == 0U) {
		LOG_WRN_RATELIMIT_RATE(1000,
			"[lk_motor_err] motor offline! no first CAN frame received (%s, rx=0x%03x)",
			(config != NULL && config->motor_label != NULL) ? config->motor_label : "unknown",
			(config != NULL) ? (unsigned int)config->rx_id : 0U);
		data->motor_data.heartbeat_status.is_alive = false;
		k_spin_unlock(&data->lock, key);
		return 0;
	}
	// TODO: 原本是打算设定一个probe机制，但是会导致heartbeat>probe,因为同时接收也会更新heartbeat时间戳
	// if (config->control_mode != MOTOR_LK_MODE_MULTI_TORQUE) { // 单电机控制模式，心跳由主动探测触发，探测时间戳为准
	// 	elapsed = probe_tick - last_tick;
	// }
	// else { // 多电机控制模式，心跳由接收回调触发，心跳时间戳为准
	// 	elapsed = current_tick - last_tick;
	// }
	elapsed = current_tick - last_tick;
	/* 如果超过阈值没有收到心跳，则认为电机掉线：清零接收值并在离线边沿告警一次 */
	if (elapsed > (uint64_t)CONFIG_BLDCM_HEARTBEAT_OFFLINE_TIMEOUT_MS) {
		data->motor_data.heartbeat_status.is_alive = false;

		/* 只有从在线->离线时，才清零并告警；避免每次轮询刷屏 */
		if (prev_alive) {
			memset(&data->motor_data.rx_data, 0, sizeof(data->motor_data.rx_data));
			LOG_ERR("[lk_motor_err] motor offline (%s, rx=0x%03x): no CAN frames for "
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

/**
 * @brief 暴露给中间件的修改发送频率接口，修改后会立即生效
 *
 * @param dev
 * @param new_freq
 * @return int
 */
static int motor_lk_can_change_tx_freq(const struct device *dev, uint16_t new_freq)
{
    motor_lk_data_t *data = dev->data;
    if (data == NULL) {
        LOG_ERR("[lk_motor_err] change transmit frequency Invalid arguments");
        return -EINVAL;
    }
    k_spinlock_key_t key = k_spin_lock(&data->lock);
    data->tx_freq = new_freq;
    k_spin_unlock(&data->lock, key);
    LOG_WRN("[lk_motor] Tx frequency changed to %u Hz", new_freq);
    return 0;
}

/**
 * @brief 获取电机心跳状态接口，供应用层/中间件调用
 *
 * @param dev
 * @return int 1: alive, 0: not alive, <0: error code
 */
static int motor_lk_can_get_heartbeat_status(const struct device *dev)
{
    int ret = motor_lk_update_heartbeat_status(dev);
    if (ret < 0) {
        return ret;
    }

    motor_lk_data_t *data = dev->data;
    if (data == NULL) {
        return -EINVAL;
    }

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
static int motor_lk_can_get_rxdata(const struct device *dev, motor_rx_data_t *rx)
{
    if (dev == NULL || rx == NULL) {
        return -EINVAL;
    }
    motor_lk_data_t *data = dev->data;
    if (data == NULL) {
        return -EINVAL;
    }
    k_spinlock_key_t key = k_spin_lock(&data->lock);
    *rx = data->motor_data.rx_data;
    k_spin_unlock(&data->lock, key);
    return 0;
}

static const motor_config_t *motor_lk_get_config(const struct device *dev)
{
	const motor_lk_config_t *config = (const motor_lk_config_t *)dev->config;
	return config != NULL ? &config->common : NULL;
}

static uint32_t motor_lk_get_capabilities(const struct device *dev)
{
	const motor_lk_config_t *config = (const motor_lk_config_t *)dev->config;
	if (config == NULL) {
		return 0U;
	}
	if (config->motor_type != MOTOR_LK_TYPE_MG && config->motor_type != MOTOR_LK_TYPE_MF &&
	    config->motor_type != MOTOR_LK_TYPE_MH) {
		return 0U;
	}
	return config->control_mode == MOTOR_LK_MODE_SINGLE_CONTROL
		       ? MOTOR_CAP_SPEED | MOTOR_CAP_POSITION
		       : 0U;
}

static int motor_lk_set_speed(const struct device *dev, float speed)
{
	const motor_lk_config_t *config = (const motor_lk_config_t *)dev->config;
	if (config == NULL || !isfinite(speed)) {
		return -EINVAL;
	}
	if (config->motor_type == MOTOR_LK_TYPE_MS || config->control_mode != MOTOR_LK_MODE_SINGLE_CONTROL) {
		return -ENOTSUP;
	}
	const float target_speed = speed * 6.0F;
	return single_speed_control(dev, CLAMP(target_speed, -32768.0F, 32767.0F), 0);
}

static int motor_lk_set_position(const struct device *dev, float position)
{
	const motor_lk_config_t *config = (const motor_lk_config_t *)dev->config;
	if (config == NULL || !isfinite(position)) {
		return -EINVAL;
	}
	if (config->motor_type == MOTOR_LK_TYPE_MS || config->control_mode != MOTOR_LK_MODE_SINGLE_CONTROL) {
		return -ENOTSUP;
	}
	return single_multi_turn_position_control_1(dev, position * 100.0F);
}

static void motor_lk_get_report(const struct device *dev, motor_report_t *report)
{
	const motor_lk_config_t *config = (const motor_lk_config_t *)dev->config;
	motor_lk_data_t *data = (motor_lk_data_t *)dev->data;
	if (config == NULL || data == NULL || report == NULL) {
		__ASSERT(false, "invalid LK report arguments");
		return;
	}
	memset(report, 0, sizeof(*report));
	if (motor_lk_can_get_heartbeat_status(dev) <= 0) {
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
		report->speed = (float)rx->speed / 6.0F / config->common.gear_ratio;
		report->valid_mask |= MOTOR_REPORT_VALID_SPEED;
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
	if (data == NULL) {
		LOG_WRN("[lk_motor_err] get_single_motor_data dev NULL");
		return NULL;
	}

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
    .motor_register = motor_lk_can_register_motor,
    .change_tx_freq = motor_lk_can_change_tx_freq,
    .set_torque_current = motor_lk_multi_torque_control,
    .is_online = motor_lk_can_get_heartbeat_status,
    .get_rx_data = motor_lk_can_get_rxdata,
	.clear_error = motor_lk_clearerror,
	.disable = motor_lk_disable,
	.enable = motor_lk_enable,
	.stop = motor_lk_stop,
	.get_config = motor_lk_get_config,
	.get_capabilities = motor_lk_get_capabilities,
	.set_torque = NULL,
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
int motor_lk_can_init(const struct device *dev)
{
	const motor_lk_config_t *config = dev->config;
	motor_lk_data_t *data = dev->data;

	if (!device_is_ready(config->can_dev)) {
		return -ENODEV;
	}

	int start_ret = can_start(config->can_dev);
	if ((start_ret < 0) && (start_ret != -EALREADY)) {
		LOG_ERR("[lk_motor_err] Failed to start CAN device, error: %d", start_ret);
		return start_ret;
	}

#if defined(CONFIG_CAN_RX_MANAGER)
	if ((config->rx_mgr == NULL) || !device_is_ready(config->rx_mgr)) {
		__ASSERT(false, "[lk_motor_err] RX manager not ready for device %s", dev->name);
		return -ENODEV;
	}
#endif
#if defined(CONFIG_CAN_TX_MANAGER)
	if ((config->tx_mgr == NULL) || !device_is_ready(config->tx_mgr)) {
		__ASSERT(false, "[lk_motor_err] TX manager not ready for device %s", dev->name);
		return -ENODEV;
	}
#endif

	data->registered = false;
	memset(&data->motor_data, 0, sizeof(data->motor_data));
	data->motor_data.interface_ptr = (void *)config;
	data->motor_data.rx_data.valid_mask = 0U;
	data->motor_data.heartbeat_status.is_alive = false;
	data->motor_data.heartbeat_status.heartbeat_timestamp = 0;

#if defined(CONFIG_BLDCM_HEARTBEAT_AUTOCHECK)
	data->dev_self = dev;
	k_work_init_delayable(&data->hb_work, motor_lk_hb_work_handler);
	(void)k_work_schedule(&data->hb_work, K_MSEC(CONFIG_BLDCM_HEARTBEAT_POLL_PERIOD_MS));
#endif

	return 0;
}

/* ---------- Devicetree helpers ---------- */

/* 获取 control-mode enum 的索引；未配置则返回 -1 */
#define MOTOR_LK_CONTROL_MODE(inst)                                                               \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, control_mode), (DT_INST_ENUM_IDX(inst, control_mode)), (-1))

#define MOTOR_LK_TYPE(inst)                                                                       \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, motor_type), (DT_INST_ENUM_IDX(inst, motor_type)), (-1))

#define MOTOR_LK_DEFINE(inst)                                                                     \
	static motor_lk_single_data_t motor_lk_single_data_##inst = {                               \
	};                                                                                         \
	static const motor_lk_config_t motor_lk_cfg_##inst = {                                   \
		.common = {                                                                             \
			.encoder_cpr = (uint16_t)DT_INST_PROP(inst, encoder_cpr), \
			.gear_ratio = (uint8_t)DT_INST_PROP(inst, gear_ratio),                              \
		},                                                                                     \
		.tx_id = (uint16_t)DT_INST_PROP(inst, tx_id),                                      \
		.rx_id = (uint16_t)DT_INST_PROP(inst, rx_id),                                      \
		.motor_label = DT_INST_PROP(inst, label),                                          \
		.motor_type = (motor_lk_type_t)MOTOR_LK_TYPE(inst),                               \
		.control_mode = (motor_lk_control_mode_t)MOTOR_LK_CONTROL_MODE(inst),             \
		.can_dev = DEVICE_DT_GET(DT_INST_PHANDLE(inst, can_bus)),                          \
		IF_ENABLED(CONFIG_CAN_RX_MANAGER, ( \
            .rx_mgr = COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, rx_manager), \
                          (DEVICE_DT_GET(DT_INST_PHANDLE(inst, rx_manager))), (NULL)), \
	        )) \
		IF_ENABLED(CONFIG_CAN_TX_MANAGER, ( \
            .tx_mgr = COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, tx_manager), \
                          (DEVICE_DT_GET(DT_INST_PHANDLE(inst, tx_manager))), (NULL)), \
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

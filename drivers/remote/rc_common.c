/* Copyright (c) 2026 RobotPilots
 * SPDX-License-Identifier: Apache-2.0
 */
#include "remote_internal.h"

#include <string.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(remote_core, CONFIG_REMOTE_LOG_LEVEL);

/* 检测按键长按时间 */
#define MOUSE_BTN_L_CNT_MAX 500  ///< ms 鼠标左键
#define MOUSE_BTN_R_CNT_MAX 500  ///< ms 鼠标右键
#define MOUSE_BTN_M_CNT_MAX 500  ///< ms 鼠标中键
#define KEY_Q_CNT_MAX       500  ///< ms Q键
#define KEY_W_CNT_MAX       1000 ///< ms W键
#define KEY_E_CNT_MAX       500  ///< ms E键
#define KEY_R_CNT_MAX       500  ///< ms R键
#define KEY_A_CNT_MAX       1000 ///< ms A键
#define KEY_S_CNT_MAX       1000 ///< ms S键
#define KEY_D_CNT_MAX       1000 ///< ms D键
#define KEY_F_CNT_MAX       500  ///< ms F键
#define KEY_G_CNT_MAX       500  ///< ms G键
#define KEY_Z_CNT_MAX       500  ///< ms Z键
#define KEY_X_CNT_MAX       500  ///< ms X键
#define KEY_C_CNT_MAX       500  ///< ms C键
#define KEY_V_CNT_MAX       500  ///< ms V键
#define KEY_B_CNT_MAX       500  ///< ms B键
#define KEY_SHIFT_CNT_MAX   500  ///< ms SHIFT键
#define KEY_CTRL_CNT_MAX    2500 ///< ms CTRL键

/**
 * @brief 初始化按键长按阈值，单位 ms，仅在设备初始化时调用。
 */
static void rc_keyboard_cnt_max_set(rc_sensor_info_t *info)
{
	info->mouse_btn_l.cnt_max = MOUSE_BTN_L_CNT_MAX;
	info->mouse_btn_r.cnt_max = MOUSE_BTN_R_CNT_MAX;
	info->mouse_btn_m.cnt_max = MOUSE_BTN_M_CNT_MAX;
	info->Q.cnt_max = KEY_Q_CNT_MAX;
	info->W.cnt_max = KEY_W_CNT_MAX;
	info->E.cnt_max = KEY_E_CNT_MAX;
	info->R.cnt_max = KEY_R_CNT_MAX;
	info->A.cnt_max = KEY_A_CNT_MAX;
	info->S.cnt_max = KEY_S_CNT_MAX;
	info->D.cnt_max = KEY_D_CNT_MAX;
	info->F.cnt_max = KEY_F_CNT_MAX;
	info->G.cnt_max = KEY_G_CNT_MAX;
	info->Z.cnt_max = KEY_Z_CNT_MAX;
	info->X.cnt_max = KEY_X_CNT_MAX;
	info->C.cnt_max = KEY_C_CNT_MAX;
	info->V.cnt_max = KEY_V_CNT_MAX;
	info->B.cnt_max = KEY_B_CNT_MAX;
	info->Shift.cnt_max = KEY_SHIFT_CNT_MAX;
	info->Ctrl.cnt_max = KEY_CTRL_CNT_MAX;
}

/**
 * @brief 更新键盘按键状态
 *  release -> release_to_press -> short_press -> long_press -> press_to_release
 *
 *  调用周期必须是 1ms：下面每次 cnt++ 代表按住时长 +1ms，
 *  这样 cnt/cnt_max 与 KEY_*_CNT_MAX 的 ms 注释才对得上。
 */
static void rc_keyboard_status_update(key_board_info_t *key)
{
	key->last_status = key->status;

	switch (key->value) {
	case 0: {
		if (key->cnt != 0) {
			key->status = KEY_BOARD_PRESS_TO_RELEASE;
			key->cnt = 0;
			LOG_DBG("Key press_to_release");
		} else {
			key->status = KEY_BOARD_RELEASE;
			key->cnt = 0;
		}
		break;
	}
	case 1: {
		key->cnt++;
		if (key->cnt == 1) {
			key->status = KEY_BOARD_RELEASE_TO_PRESS;
			LOG_DBG("Key release_to_press");
		} else if (key->cnt >= key->cnt_max) {
			key->status = KEY_BOARD_LONG_PRESS;
			key->cnt = key->cnt_max;
			LOG_DBG("Key long_press (cnt=%d)", key->cnt_max);
		} else {
			key->status = KEY_BOARD_SHORT_PRESS;
		}
	}
	}
}

/**
 * @brief 推进全部键鼠按键一个 1ms 周期，调用方持有 state_lock。
 */
static void rc_keyboard_update(rc_sensor_info_t *info)
{
	rc_keyboard_status_update(&info->mouse_btn_l);
	rc_keyboard_status_update(&info->mouse_btn_r);
	rc_keyboard_status_update(&info->mouse_btn_m);
	rc_keyboard_status_update(&info->Q);
	rc_keyboard_status_update(&info->W);
	rc_keyboard_status_update(&info->E);
	rc_keyboard_status_update(&info->R);
	rc_keyboard_status_update(&info->A);
	rc_keyboard_status_update(&info->S);
	rc_keyboard_status_update(&info->D);
	rc_keyboard_status_update(&info->F);
	rc_keyboard_status_update(&info->G);
	rc_keyboard_status_update(&info->Z);
	rc_keyboard_status_update(&info->X);
	rc_keyboard_status_update(&info->C);
	rc_keyboard_status_update(&info->V);
	rc_keyboard_status_update(&info->B);
	rc_keyboard_status_update(&info->Shift);
	rc_keyboard_status_update(&info->Ctrl);
}

/**
 * @brief 鼠标速度均值滤波
 *
 * 滑窗保存在每设备私有状态中；调用方持有 state_lock。
 */
static void rc_interrupt_update(struct remote_data *data)
{
	rc_sensor_info_t *info = &data->remote_info.info;
	uint8_t index = data->mouse_win_idx;

	if (index >= RC_SMOOTH_TIMES) {
		index = 0;
	}

	info->mouse_x -= (float)data->mouse_vx_win[index] / (float)RC_SMOOTH_TIMES;
	info->mouse_y -= (float)data->mouse_vy_win[index] / (float)RC_SMOOTH_TIMES;
	data->mouse_vx_win[index] = info->mouse_vx;
	data->mouse_vy_win[index] = info->mouse_vy;
	info->mouse_x += (float)data->mouse_vx_win[index] / (float)RC_SMOOTH_TIMES;
	info->mouse_y += (float)data->mouse_vy_win[index] / (float)RC_SMOOTH_TIMES;

	data->mouse_win_idx = index + 1;
}

/**
 * @brief 求协议通道绝对值，输入为 11bit 通道去中位偏移后的值。
 */
static int16_t abs_int16(int16_t x)
{
	return x < 0 ? -x : x;
}

/**
 * @brief 更新拨轮行程翻转并检查通道范围，调用方持有 state_lock。
 */
static void rc_sensor_check(struct remote_data *data)
{
	rc_sensor_info_t *info = &data->remote_info.info;

	if ((abs_int16(data->thumbwheel_last) < abs_int16(info->thumbwheel.value)) &&
	    (abs_int16(data->thumbwheel_record) < abs_int16(info->thumbwheel.value))) {
		data->thumbwheel_record = info->thumbwheel.value;
	}

	if ((info->thumbwheel.value == 0) && (data->thumbwheel_record != 0)) {
		for (int i = 0; i < 4; i++) {
			if (data->tw_step_value[i] > 0 && data->thumbwheel_record > 0) {
				if (data->thumbwheel_record >= data->tw_step_value[i]) {
					info->thumbwheel.step[i] = !info->thumbwheel.step[i];
					LOG_DBG("Thumbwheel step[%d] toggled to %d", i,
						info->thumbwheel.step[i]);
					data->thumbwheel_record = 0;
				}
			}
			if (data->tw_step_value[i] < 0 && data->thumbwheel_record < 0) {
				if (data->thumbwheel_record <= data->tw_step_value[i]) {
					info->thumbwheel.step[i] = !info->thumbwheel.step[i];
					LOG_DBG("Thumbwheel step[%d] toggled to %d", i,
						info->thumbwheel.step[i]);
					data->thumbwheel_record = 0;
				}
			}
		}
		data->thumbwheel_record = 0;
	}

	data->thumbwheel_last = info->thumbwheel.value;

	if (abs_int16(info->ch0) > 660 || abs_int16(info->ch1) > 660 ||
	    abs_int16(info->ch2) > 660 || abs_int16(info->ch3) > 660) {
		data->remote_info.err = DEV_DATA_ERR;
		LOG_WRN("Remote Data Err: ch0=%d ch1=%d ch2=%d ch3=%d", info->ch0, info->ch1,
			info->ch2, info->ch3);
		info->ch0 = 0;
		info->ch1 = 0;
		info->ch2 = 0;
		info->ch3 = 0;
		info->s1 = RC_SW_MID;
		info->s2 = RC_SW_MID;
		info->thumbwheel.value = 0;
		data->thumbwheel_last = 0;
		info->thumbwheel.step[RC_TB_UP] = 0;
		info->thumbwheel.step[RC_TB_MU] = 0;
		info->thumbwheel.step[RC_TB_MD] = 0;
		info->thumbwheel.step[RC_TB_DN] = 0;
	} else {
		data->remote_info.err = NORMAL;
	}
}

static struct remote_data *rc_parsers[RC_MAX_PARSERS]; ///< 已初始化的解析实例
static struct k_spinlock rc_parsers_lock;              ///< 保护解析实例的发布和读取
K_SEM_DEFINE(rc_parse_sem, 0, 1);

/**
 * @brief 处理一帧：校验、解码、键值展开、通道检查、滤波、置在线、通知。
 * @param data 所属设备的私有状态，仅由解析线程调用。
 * @param generation 本帧字节所属接收代次，提交前须与当前代次一致。
 */
static void rc_parser_handle_frame(struct remote_data *data, atomic_val_t generation)
{
	const struct remote_config *cfg = data->dev->config;
	const struct remote_protocol *protocol = cfg->protocol;
	rc_sensor_t remote_info;
	remote_data_ready_cb_t cb;
	void *user_data;

	if (protocol->frame_check != NULL &&
	    !protocol->frame_check(data->frame, protocol->frame_size)) {
		return;
	}

	k_spinlock_key_t key = k_spin_lock(&data->state_lock);
	if (generation != atomic_get(&data->rx_generation)) {
		k_spin_unlock(&data->state_lock, key);
		return;
	}
	rc_sensor_info_t *info = &data->remote_info.info;
	protocol->parse(data->frame, info);
	info->W.value = (info->key_v & RC_KEY_W) != 0;
	info->S.value = (info->key_v & RC_KEY_S) != 0;
	info->A.value = (info->key_v & RC_KEY_A) != 0;
	info->D.value = (info->key_v & RC_KEY_D) != 0;
	info->Shift.value = (info->key_v & RC_KEY_SHIFT) != 0;
	info->Ctrl.value = (info->key_v & RC_KEY_CTRL) != 0;
	info->Q.value = (info->key_v & RC_KEY_Q) != 0;
	info->E.value = (info->key_v & RC_KEY_E) != 0;
	info->R.value = (info->key_v & RC_KEY_R) != 0;
	info->F.value = (info->key_v & RC_KEY_F) != 0;
	info->G.value = (info->key_v & RC_KEY_G) != 0;
	info->Z.value = (info->key_v & RC_KEY_Z) != 0;
	info->X.value = (info->key_v & RC_KEY_X) != 0;
	info->C.value = (info->key_v & RC_KEY_C) != 0;
	info->V.value = (info->key_v & RC_KEY_V) != 0;
	info->B.value = (info->key_v & RC_KEY_B) != 0;

	data->offline_cnt = 0;
	data->rx_recover_pending = false;
	rc_sensor_check(data);
	rc_interrupt_update(data);
	data->remote_info.is_online = true;

	cb = data->cb;
	user_data = data->user_data;
	if (cb != NULL) {
		remote_info = data->remote_info;
	}
	k_spin_unlock(&data->state_lock, key);

	if (cb != NULL) {
		cb(data->dev, &remote_info, user_data);
	}
}

/**
 * @brief 按接收块顺序应用帧边界，并在重启时丢弃旧代次剩余字节。
 * @param data 仅由公共解析线程消费的设备状态。
 */
static void rc_parser_drain(struct remote_data *data)
{
	const struct remote_config *cfg = data->dev->config;
	struct remote_rx_chunk chunk;

	while (k_msgq_get(&data->rx_queue, &chunk, K_NO_WAIT) == 0) {
		if (chunk.generation != atomic_get(&data->rx_generation)) {
			data->frame_idx = 0;
			continue;
		}
		if (chunk.new_frame) {
			data->frame_idx = 0;
		}
		for (uint8_t i = 0; i < chunk.len; i++) {
			if (chunk.generation != atomic_get(&data->rx_generation)) {
				data->frame_idx = 0;
				break;
			}
			data->frame[data->frame_idx++] = chunk.data[i];
			if (data->frame_idx == cfg->protocol->frame_size) {
				rc_parser_handle_frame(data, chunk.generation);
				data->frame_idx = 0;
			}
		}
	}
}

/**
 * @brief 公共解析线程，UART 唤醒后消费各设备缓冲。
 */
static void rc_parse_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	for (;;) {
		k_sem_take(&rc_parse_sem, K_FOREVER);
		for (size_t i = 0; i < ARRAY_SIZE(rc_parsers); i++) {
			k_spinlock_key_t key = k_spin_lock(&rc_parsers_lock);
			struct remote_data *data = rc_parsers[i];
			k_spin_unlock(&rc_parsers_lock, key);
			if (data != NULL) {
				rc_parser_drain(data);
			}
		}
	}
}

K_THREAD_DEFINE(rc_parse_thread, RC_PARSE_THREAD_STACK_SIZE, rc_parse_thread_fn, NULL, NULL, NULL,
		RC_PARSE_THREAD_PRIO, 0, 0);

/**
 * @brief UART 回调：搬运字节和响应双缓冲事件，不执行协议解析。
 * @param uart_dev UART 设备。
 * @param event UART 异步事件，字节仅在本次回调中使用。
 * @param user_data 初始化时绑定的遥控器设备。
 */
static void uart_callback(const struct device *uart_dev, struct uart_event *event, void *user_data)
{
	ARG_UNUSED(uart_dev);
	const struct device *dev = user_data;
	struct remote_data *data = dev->data;
	const struct remote_config *cfg = dev->config;

	switch (event->type) {
	case UART_RX_RDY: {
		size_t len = event->data.rx.len;
		if (len == 0) {
			break;
		}
		const uint8_t *chunk = event->data.rx.buf + event->data.rx.offset;
		uint32_t now = k_uptime_get_32();
		k_spinlock_key_t key = k_spin_lock(&data->state_lock);
		bool gap = (now - data->last_feed_ms) >= RC_FRAME_GAP_MS;
		data->last_feed_ms = now;
		if (data->rx_wait_gap && !gap) {
			k_spin_unlock(&data->state_lock, key);
			break;
		}
		data->rx_wait_gap = false;
		struct remote_rx_chunk received = {
			.generation = atomic_get(&data->rx_generation),
			.len = len,
			.new_frame = gap || data->rx_new_frame,
		};
		/* RX_RDY 的长度受已交给 UART 的 DMA 缓冲长度约束，最大为 64 字节。 */
		memcpy(received.data, chunk, len);
		int ret = k_msgq_put(&data->rx_queue, &received, K_NO_WAIT);
		if (ret == 0) {
			data->rx_new_frame = false;
		} else {
			atomic_inc(&data->rx_generation);
			k_msgq_purge(&data->rx_queue);
			data->rx_new_frame = true;
			data->rx_wait_gap = true;
		}
		k_spin_unlock(&data->state_lock, key);
		if (ret != 0) {
			LOG_WRN("rx queue full, waiting for next frame gap");
		}
		k_sem_give(&rc_parse_sem);
		break;
	}
	case UART_RX_BUF_REQUEST:
		data->dma_buf_idx = (data->dma_buf_idx + 1) % 2;
		uart_rx_buf_rsp(cfg->uart, data->dma_buf[data->dma_buf_idx],
				cfg->protocol->dma_buf_size);
		break;
	case UART_RX_DISABLED: {
		k_spinlock_key_t key = k_spin_lock(&data->state_lock);
		atomic_inc(&data->rx_generation);
		k_msgq_purge(&data->rx_queue);
		data->rx_new_frame = true;
		data->rx_wait_gap = false;
		data->dma_buf_idx = 0;
		data->last_feed_ms = k_uptime_get_32();
		data->rx_recover_pending = true;
		data->offline_cnt = data->offline_max_cnt;
		data->remote_info.is_online = false;
		k_spin_unlock(&data->state_lock, key);
		k_work_submit(&data->rx_recovery_work);
		break;
	}
	case UART_RX_STOPPED:
		LOG_ERR("RX_STOPPED: reason %d", event->data.rx_stop.reason);
		uart_rx_disable(cfg->uart);
		break;
	case UART_RX_BUF_RELEASED:
		break;
	default:
		LOG_WRN("Undefined UART behavior: %d", event->type);
		break;
	}
}

/**
 * @brief 在系统工作队列中尝试恢复 UART，失败后由下一次 1ms 节拍重试。
 * @param work 本设备的恢复任务。UART 调用和日志均在状态锁外执行。
 */
static void rc_rx_recovery_handler(struct k_work *work)
{
	struct remote_data *data = CONTAINER_OF(work, struct remote_data, rx_recovery_work);
	const struct remote_config *cfg = data->dev->config;
	k_spinlock_key_t key = k_spin_lock(&data->state_lock);
	if (!data->rx_recover_pending) {
		k_spin_unlock(&data->state_lock, key);
		return;
	}
	atomic_val_t generation = atomic_get(&data->rx_generation);
	data->dma_buf_idx = 0;
	k_spin_unlock(&data->state_lock, key);

	int ret = uart_rx_enable(cfg->uart, data->dma_buf[0], cfg->protocol->dma_buf_size,
				 RC_UART_RX_TIMEOUT_US);
	bool report_error = false;
	key = k_spin_lock(&data->state_lock);
	if (generation == atomic_get(&data->rx_generation) && data->rx_recover_pending) {
		if (ret < 0) {
			report_error = data->remote_info.err != DEV_RX_ERR;
			data->remote_info.err = DEV_RX_ERR;
			data->remote_info.is_online = false;
			data->offline_cnt = data->offline_max_cnt;
		} else {
			data->rx_recover_pending = false;
			if (data->remote_info.err == DEV_RX_ERR) {
				data->remote_info.err = NORMAL;
			}
		}
	}
	k_spin_unlock(&data->state_lock, key);
	if (report_error) {
		LOG_ERR("Failed to restart RX on %s: %d; retrying every 1ms", cfg->uart->name, ret);
	}
}

/**
 * @brief 1ms 周期心跳，同时维护在线按键并提交待执行的 UART 恢复任务。
 * @param timer 本设备的周期定时器。此处不调用 UART 接收 API。
 */
static void rc_tick(struct k_timer *timer)
{
	struct remote_data *data = CONTAINER_OF(timer, struct remote_data, tick_timer);
	k_spinlock_key_t key = k_spin_lock(&data->state_lock);
	if (data->offline_cnt < data->offline_max_cnt) {
		data->offline_cnt++;
	}
	bool recover = data->rx_recover_pending;
	if (recover || data->offline_cnt >= data->offline_max_cnt) {
		data->remote_info.is_online = false;
	}
	if (data->remote_info.is_online) {
		rc_keyboard_update(&data->remote_info.info);
	}
	k_spin_unlock(&data->state_lock, key);
	if (recover) {
		k_work_submit(&data->rx_recovery_work);
	}
}

/**
 * @brief 持锁复制当前状态；参数和设备就绪状态由公共入口检查。
 */
static int rc_read(const struct device *dev, rc_sensor_t *remote_info)
{
	struct remote_data *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->state_lock);
	*remote_info = data->remote_info;
	k_spin_unlock(&data->state_lock, key);
	return 0;
}

/**
 * @brief 将回调和上下文作为一对替换，不等待已开始的回调结束。
 */
static int rc_set_data_ready_cb(const struct device *dev, remote_data_ready_cb_t cb,
				void *user_data)
{
	struct remote_data *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->state_lock);
	data->cb = cb;
	data->user_data = user_data;
	k_spin_unlock(&data->state_lock, key);
	return 0;
}

const struct remote_driver_api remote_api = {
	.read = rc_read,
	.set_data_ready_cb = rc_set_data_ready_cb,
};

/**
 * @brief 初始化公共运行状态，在启用 UART 前准备好全部接收上下文。
 * @param dev 配置和数据分别指向 remote_config 与 remote_data 的设备。
 * @return 成功为 0，失败为 UART 错误、-ENODEV 或 -ENOMEM。
 */
int remote_init(const struct device *dev)
{
	struct remote_data *data = dev->data;
	const struct remote_config *cfg = dev->config;

	if (!device_is_ready(cfg->uart)) {
		return -ENODEV;
	}

	data->dev = dev;
	data->remote_info = (rc_sensor_t){
		.info = {.s1 = RC_SW_MID, .s2 = RC_SW_MID},
		.is_online = false,
		.err = NORMAL,
	};
	data->tw_step_value[0] = -RC_TW_OFFSET;
	data->tw_step_value[1] = RC_TW_OFFSET;
	data->tw_step_value[2] = -RC_TW_MOUSE_OFFSET;
	data->tw_step_value[3] = RC_TW_MOUSE_OFFSET;
	data->offline_max_cnt = RC_OFFLINE_MAX_CNT;
	data->offline_cnt = data->offline_max_cnt;
	data->last_feed_ms = k_uptime_get_32();
	data->rx_new_frame = true;
	rc_keyboard_cnt_max_set(&data->remote_info.info);
	k_msgq_init(&data->rx_queue, data->rx_storage, sizeof(struct remote_rx_chunk),
		    RC_RX_QUEUE_DEPTH);
	k_work_init(&data->rx_recovery_work, rc_rx_recovery_handler);
	k_timer_init(&data->tick_timer, rc_tick, NULL);

	size_t slot;
	k_spinlock_key_t key = k_spin_lock(&rc_parsers_lock);
	for (slot = 0; slot < ARRAY_SIZE(rc_parsers); slot++) {
		if (rc_parsers[slot] == NULL) {
			rc_parsers[slot] = data;
			break;
		}
	}
	k_spin_unlock(&rc_parsers_lock, key);
	if (slot == ARRAY_SIZE(rc_parsers)) {
		data->remote_info.err = DEV_INIT_ERR;
		return -ENOMEM;
	}

	int ret = uart_callback_set(cfg->uart, uart_callback, (void *)dev);
	if (ret == 0) {
		ret = uart_rx_enable(cfg->uart, data->dma_buf[0], cfg->protocol->dma_buf_size,
				     RC_UART_RX_TIMEOUT_US);
	}
	if (ret < 0) {
		key = k_spin_lock(&rc_parsers_lock);
		rc_parsers[slot] = NULL;
		k_spin_unlock(&rc_parsers_lock, key);
		data->remote_info.err = DEV_INIT_ERR;
		return ret;
	}

	k_timer_start(&data->tick_timer, K_MSEC(RC_HEARTBEAT_MS), K_MSEC(RC_HEARTBEAT_MS));
	LOG_INF("Remote initialized on %s", cfg->uart->name);
	return 0;
}

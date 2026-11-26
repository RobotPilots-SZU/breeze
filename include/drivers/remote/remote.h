/* breeze/include/drivers/remote/remote.h */
/*
 * Copyright (c) 2025 RobotPilots
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DRIVERS_REMOTE_H_
#define DRIVERS_REMOTE_H_

#include <errno.h>
#include <stddef.h>
#include <zephyr/device.h>
#include <zephyr/types.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ----------------------- RC Channel Definition------------------------------*/

#define RC_CH_VALUE_MIN        ((uint16_t)364)
#define RC_CH_VALUE_OFFSET     ((uint16_t)1024)
#define RC_CH_VALUE_MAX        ((uint16_t)1684)
#define RC_CH_VALUE_SIDE_WIDTH ((RC_CH_VALUE_MAX - RC_CH_VALUE_MIN) / 2)

/* ----------------------- RC Switch Definition-------------------------------*/

#define RC_SW_UP   ((uint16_t)1)
#define RC_SW_MID  ((uint16_t)3)
#define RC_SW_DOWN ((uint16_t)2)

/* ----------------------- RC Thumbwheel
 * Definition-------------------------------*/

#define RC_TB_UP ((uint16_t)0)
#define RC_TB_MU ((uint16_t)1)
#define RC_TB_MD ((uint16_t)3)
#define RC_TB_DN ((uint16_t)2)

/* ----------------------- Key Definition-------------------------------- */

#define KEY_PRESSED_OFFSET_W     ((uint16_t)0x01 << 0)
#define KEY_PRESSED_OFFSET_S     ((uint16_t)0x01 << 1)
#define KEY_PRESSED_OFFSET_A     ((uint16_t)0x01 << 2)
#define KEY_PRESSED_OFFSET_D     ((uint16_t)0x01 << 3)
#define KEY_PRESSED_OFFSET_SHIFT ((uint16_t)0x01 << 4)
#define KEY_PRESSED_OFFSET_CTRL  ((uint16_t)0x01 << 5)
#define KEY_PRESSED_OFFSET_Q     ((uint16_t)0x01 << 6)
#define KEY_PRESSED_OFFSET_E     ((uint16_t)0x01 << 7)
#define KEY_PRESSED_OFFSET_R     ((uint16_t)0x01 << 8)
#define KEY_PRESSED_OFFSET_F     ((uint16_t)0x01 << 9)
#define KEY_PRESSED_OFFSET_G     ((uint16_t)0x01 << 10)
#define KEY_PRESSED_OFFSET_Z     ((uint16_t)0x01 << 11)
#define KEY_PRESSED_OFFSET_X     ((uint16_t)0x01 << 12)
#define KEY_PRESSED_OFFSET_C     ((uint16_t)0x01 << 13)
#define KEY_PRESSED_OFFSET_V     ((uint16_t)0x01 << 14)
#define KEY_PRESSED_OFFSET_B     ((uint16_t)0x01 << 15)

/* ----------------------- Macro Helpers (accepts rc_sensor_info_t ptr)
 * -------------------------------- */
#define REMOTE_SW1_VALUE(p)         ((p)->s1)
#define REMOTE_SW2_VALUE(p)         ((p)->s2)
#define REMOTE_LEFT_CH_LR_VALUE(p)  ((p)->ch2)
#define REMOTE_LEFT_CH_UD_VALUE(p)  ((p)->ch3)
#define REMOTE_RIGH_CH_LR_VALUE(p)  ((p)->ch0)
#define REMOTE_RIGH_CH_UD_VALUE(p)  ((p)->ch1)
#define REMOTE_THUMB_WHEEL_VALUE(p) ((p)->thumbwheel.value)

#define REMOTE_SW1_UP(p)   ((p)->s1 == RC_SW_UP)
#define REMOTE_SW1_MID(p)  ((p)->s1 == RC_SW_MID)
#define REMOTE_SW1_DOWN(p) ((p)->s1 == RC_SW_DOWN)
#define REMOTE_SW2_UP(p)   ((p)->s2 == RC_SW_UP)
#define REMOTE_SW2_MID(p)  ((p)->s2 == RC_SW_MID)
#define REMOTE_SW2_DOWN(p) ((p)->s2 == RC_SW_DOWN)

#define MOUSE_X_MOVE_SPEED(p)   ((p)->mouse_vx)
#define MOUSE_Y_MOVE_SPEED(p)   ((p)->mouse_vy)
#define MOUSE_Z_MOVE_SPEED(p)   ((p)->mouse_vz)
#define MOUSE_PRESSED_LEFT(p)   ((p)->mouse_btn_l.value == 1)
#define MOUSE_PRESSED_RIGHT(p)  ((p)->mouse_btn_r.value == 1)
#define MOUSE_PRESSED_MIDDLE(p) ((p)->mouse_btn_m.value == 1)
#define KEY_PRESSED(p)          ((p)->key_v)
#define KEY_PRESSED_W(p)        (((p)->key_v & KEY_PRESSED_OFFSET_W) != 0)
#define KEY_PRESSED_S(p)        (((p)->key_v & KEY_PRESSED_OFFSET_S) != 0)
#define KEY_PRESSED_A(p)        (((p)->key_v & KEY_PRESSED_OFFSET_A) != 0)
#define KEY_PRESSED_D(p)        (((p)->key_v & KEY_PRESSED_OFFSET_D) != 0)
#define KEY_PRESSED_Q(p)        (((p)->key_v & KEY_PRESSED_OFFSET_Q) != 0)
#define KEY_PRESSED_E(p)        (((p)->key_v & KEY_PRESSED_OFFSET_E) != 0)
#define KEY_PRESSED_G(p)        (((p)->key_v & KEY_PRESSED_OFFSET_G) != 0)
#define KEY_PRESSED_X(p)        (((p)->key_v & KEY_PRESSED_OFFSET_X) != 0)
#define KEY_PRESSED_Z(p)        (((p)->key_v & KEY_PRESSED_OFFSET_Z) != 0)
#define KEY_PRESSED_C(p)        (((p)->key_v & KEY_PRESSED_OFFSET_C) != 0)
#define KEY_PRESSED_B(p)        (((p)->key_v & KEY_PRESSED_OFFSET_B) != 0)
#define KEY_PRESSED_V(p)        (((p)->key_v & KEY_PRESSED_OFFSET_V) != 0)
#define KEY_PRESSED_F(p)        (((p)->key_v & KEY_PRESSED_OFFSET_F) != 0)
#define KEY_PRESSED_R(p)        (((p)->key_v & KEY_PRESSED_OFFSET_R) != 0)
#define KEY_PRESSED_CTRL(p)     (((p)->key_v & KEY_PRESSED_OFFSET_CTRL) != 0)
#define KEY_PRESSED_SHIFT(p)    (((p)->key_v & KEY_PRESSED_OFFSET_SHIFT) != 0)

/** 遥控器状态码。 */
typedef enum {
	NORMAL,       ///< 正常
	DEV_INIT_ERR, ///< 设备初始化失败
	DEV_DATA_ERR, ///< 当前帧通道数据越界
	DEV_RX_ERR,   ///< UART 运行时接收恢复失败，驱动正在自动重试
} dev_errno_t;

/** 按键状态；边沿只保持一个 1ms 更新周期。 */
typedef enum {
	KEY_BOARD_RELEASE,          ///< 松开
	KEY_BOARD_RELEASE_TO_PRESS, ///< 刚按下
	KEY_BOARD_SHORT_PRESS,      ///< 按住且未达到长按阈值
	KEY_BOARD_LONG_PRESS,       ///< 已达到长按阈值，持续按住时保持
	KEY_BOARD_PRESS_TO_RELEASE, ///< 刚松开
} key_board_status_e;

typedef struct {
	uint8_t value;                  ///< 当前按键值：0 松开，1 按下
	key_board_status_e status;      ///< 驱动自动维护的当前状态
	key_board_status_e last_status; ///< 上一个 1ms 周期的状态
	int16_t cnt;                    ///< 已按住时长，单位 ms，达到阈值后饱和
	int16_t cnt_max;                ///< 长按阈值，单位 ms
} key_board_info_t;

typedef struct {
	int16_t value;   ///< 去中位偏移后的拨轮值
	uint8_t step[4]; ///< 拨轮行程触发的翻转状态，索引使用 RC_TB_* 宏
} thumbwheel_info_t;

/** 应用可读取的信号和状态；驱动内部缓冲、历史与配置不在此结构中。 */
typedef struct {
	int16_t ch0;                  ///< 右摇杆左右，正常范围 -660 到 660
	int16_t ch1;                  ///< 右摇杆上下，正常范围 -660 到 660
	int16_t ch2;                  ///< 左摇杆左右，正常范围 -660 到 660
	int16_t ch3;                  ///< 左摇杆上下，正常范围 -660 到 660
	uint8_t s1;                   ///< 仅 DT7：开关 1，使用 RC_SW_*；VT13 中为占位值 RC_SW_MID
	uint8_t s2;                   ///< 仅 DT7：开关 2，使用 RC_SW_*；VT13 中为占位值 RC_SW_MID
	uint8_t mode_switch;          ///< 仅 VT13：原始挡位 0=C、1=N、2=S；DT7 中为占位值 0
	thumbwheel_info_t thumbwheel; ///< 拨轮值和行程翻转状态
	int16_t mouse_vx;             ///< 鼠标 x 轴协议原始有符号值
	int16_t mouse_vy;             ///< 鼠标 y 轴协议原始有符号值
	int16_t mouse_vz;             ///< 鼠标 z 轴协议原始有符号值
	float mouse_x;                ///< x 轴最近 10 帧均值，启动窗口补零
	float mouse_y;                ///< y 轴最近 10 帧均值，启动窗口补零
	float mouse_z;                ///< 保留字段，当前未实现 z 轴滤波
	key_board_info_t mouse_btn_l; ///< 鼠标左键
	key_board_info_t mouse_btn_r; ///< 鼠标右键
	key_board_info_t mouse_btn_m; ///< 仅 VT13：鼠标中键；DT7 中 value=0、status=KEY_BOARD_RELEASE
	key_board_info_t Q;           ///< Q 键状态
	key_board_info_t W;           ///< W 键状态
	key_board_info_t E;           ///< E 键状态
	key_board_info_t R;           ///< R 键状态
	key_board_info_t A;           ///< A 键状态
	key_board_info_t S;           ///< S 键状态
	key_board_info_t D;           ///< D 键状态
	key_board_info_t F;           ///< F 键状态
	key_board_info_t G;           ///< G 键状态
	key_board_info_t Z;           ///< Z 键状态
	key_board_info_t X;           ///< X 键状态
	key_board_info_t C;           ///< C 键状态
	key_board_info_t V;           ///< V 键状态
	key_board_info_t B;           ///< B 键状态
	key_board_info_t Shift;       ///< Shift 键状态
	key_board_info_t Ctrl;        ///< Ctrl 键状态
	uint16_t key_v;               ///< 键盘原始位图，位定义使用 KEY_PRESSED_OFFSET_*
	uint8_t stop;                 ///< 仅 VT13：暂停键，0 松开、1 按下；DT7 中固定为 0
	uint8_t left_button;          ///< 仅 VT13：左自定义键，0 松开、1 按下；DT7 中固定为 0
	uint8_t right_button;         ///< 仅 VT13：右自定义键，0 松开、1 按下；DT7 中固定为 0
	uint8_t shutter;              ///< 仅 VT13：扳机键，0 松开、1 按下；DT7 中固定为 0
	uint32_t tt1;                 ///< 保留字段，不使用，固定为 0
	uint32_t tt2;                 ///< 保留字段，不使用，固定为 0
	uint32_t ttp;                 ///< 保留字段，不使用，固定为 0
} rc_sensor_info_t;

typedef struct {
	rc_sensor_info_t info; ///< 独立的数据及按键状态副本
	bool is_online;        ///< 当前在线状态；离线时信号保留最后值
	dev_errno_t err;       ///< 当前错误状态，使用数据前应同时检查
} remote_info_t;

/**
 * @brief 接收整帧处理后的数据通知。
 *
 * 在驱动解析线程中、状态锁外调用。remote_info 仅在本次调用期间有效，
 * 长期保存时须复制；允许在回调中调用 remote_read() 或重新注册回调。
 * 回调应及时返回，耗时业务应交给应用任务。此通知不保证捕获按键边沿，
 * 也不通知离线变化。通道越界时仍可能通知，须检查 err 和 is_online。
 *
 * @param dev 遥控器设备。
 * @param remote_info 本次整帧处理后的只读快照。
 * @param user_data 注册时提供的应用上下文。
 */
typedef void (*remote_data_ready_cb_t)(const struct device *dev, const remote_info_t *remote_info,
				       void *user_data);

/** 驱动操作表；应用通过下面的统一入口调用。 */
struct remote_driver_api {
	int (*read)(const struct device *dev,
		    remote_info_t *remote_info); ///< 复制状态
	int (*set_data_ready_cb)(const struct device *dev, remote_data_ready_cb_t cb,
				 void *user_data); ///< 注册或取消整帧通知
};

/**
 * @brief 复制遥控器当前状态，不等待新帧。
 *
 * 允许线程及普通中断上下文调用。快照与驱动内部状态独立，可由调用者修改。
 * 尚未收到数据时成功返回初始化后的离线状态；按键状态由驱动每 1ms 更新，
 * 边沿仅保持一个更新周期，低频读取可能漏掉。
 *
 * @param dev 已初始化的遥控器设备。
 * @param remote_info 接收完整状态的输出地址。
 * @retval 0 读取成功，包括当前离线的情况。
 * @retval -EINVAL dev 或 remote_info 为空。
 * @retval -ENODEV 设备尚未就绪。
 * @retval -ENOSYS 设备未提供读取操作。
 */
static inline int remote_read(const struct device *dev, remote_info_t *remote_info)
{
	if (dev == NULL || remote_info == NULL) {
		return -EINVAL;
	}
	if (!device_is_ready(dev)) {
		return -ENODEV;
	}
	const struct remote_driver_api *api = (const struct remote_driver_api *)dev->api;
	if (api == NULL || api->read == NULL) {
		return -ENOSYS;
	}
	return api->read(dev, remote_info);
}

/**
 * @brief 注册或替换整帧数据回调，cb 为 NULL 时取消注册。
 *
 * 允许线程及普通中断上下文调用。设备始终接收和解析数据，注册不会补发历史帧。
 * 回调与 user_data 一起替换；取消或替换时，已开始的旧回调允许执行结束，
 * 应用须保证其 user_data 在该回调结束前有效。
 *
 * @param dev 已初始化的遥控器设备。
 * @param cb 回调函数或 NULL。
 * @param user_data 传给回调的应用上下文。
 * @retval 0 注册或取消成功。
 * @retval -EINVAL dev 为空。
 * @retval -ENODEV 设备尚未就绪。
 * @retval -ENOSYS 设备未提供回调注册操作。
 */
static inline int remote_set_data_ready_cb(const struct device *dev, remote_data_ready_cb_t cb,
					   void *user_data)
{
	if (dev == NULL) {
		return -EINVAL;
	}
	if (!device_is_ready(dev)) {
		return -ENODEV;
	}
	const struct remote_driver_api *api = (const struct remote_driver_api *)dev->api;
	if (api == NULL || api->set_data_ready_cb == NULL) {
		return -ENOSYS;
	}
	return api->set_data_ready_cb(dev, cb, user_data);
}

#ifdef __cplusplus
}
#endif

#endif /* DRIVERS_REMOTE_H_ */

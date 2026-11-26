/* Copyright (c) 2026 RobotPilots
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef REMOTE_INTERNAL_H_
#define REMOTE_INTERNAL_H_

#include <drivers/remote/remote.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

#define RC_FRAME_MAX_SIZE          21
#define RC_DMA_MAX_SIZE            64
#define RC_RX_QUEUE_DEPTH          8
#define RC_MAX_PARSERS             2
#define RC_FRAME_GAP_MS            5
#define RC_PARSE_THREAD_STACK_SIZE 2048
#define RC_PARSE_THREAD_PRIO       7
#define RC_HEARTBEAT_MS            1
#define RC_OFFLINE_MAX_CNT         60
#define RC_TW_OFFSET               650
#define RC_TW_MOUSE_OFFSET         400
#define RC_UART_RX_TIMEOUT_US      1000
#define RC_SMOOTH_TIMES            10

/** 只在驱动内使用的协议差异描述。 */
struct remote_protocol {
	uint8_t frame_size;    ///< 一帧字节数
	uint8_t dma_buf_size;  ///< 每个 DMA 缓冲实际交给 UART 的长度
	bool (*frame_check)(const uint8_t *frame, size_t len);       ///< 整帧校验，可为 NULL
	void (*parse)(const uint8_t *frame, rc_sensor_info_t *info); ///< 仅解码帧信号
};

struct remote_config {
	const struct device *uart;              ///< devicetree 指定的 UART
	const struct remote_protocol *protocol; ///< 不可变协议描述
};

/** UART 回调复制的数据块；边界和接收代次始终与对应字节一起排队。 */
struct remote_rx_chunk {
	atomic_val_t generation;       ///< 收到本块时的接收代次
	uint8_t len;                   ///< 本块有效字节数，不超过 RC_DMA_MAX_SIZE
	bool new_frame;                ///< 本块之前存在帧间隙，或本块为重启后首块
	uint8_t data[RC_DMA_MAX_SIZE]; ///< 独立字节副本，不持有 DMA 缓冲指针
};

/** 每设备独立的运行状态；应用不能直接访问。 */
struct remote_data {
	const struct device *dev;                          ///< 所属遥控器设备
	remote_info_t remote_info;                        ///< 当前对外状态
	struct k_spinlock state_lock;                      ///< 保护快照、状态历史及回调注册对
	remote_data_ready_cb_t cb;                         ///< 整帧处理后的应用回调
	void *user_data;                                   ///< 与 cb 一起受锁保护的上下文
	struct k_timer tick_timer;                         ///< 1ms 心跳和按键节拍
	struct k_work rx_recovery_work;                    ///< 系统工作队列中的 UART 恢复任务
	bool rx_recover_pending;                           ///< UART 待恢复，受状态锁保护
	int16_t tw_step_value[4];                          ///< 拨轮行程翻转阈值
	int16_t thumbwheel_last;                           ///< 上一帧拨轮值
	int16_t thumbwheel_record;                         ///< 当前拨轮行程峰值
	int16_t mouse_vx_win[RC_SMOOTH_TIMES];             ///< 鼠标 x 滤波窗口
	int16_t mouse_vy_win[RC_SMOOTH_TIMES];             ///< 鼠标 y 滤波窗口
	uint8_t mouse_win_idx;                             ///< 滤波窗口写指针
	int16_t offline_cnt;                               ///< 未收到帧的 1ms 心跳次数
	int16_t offline_max_cnt;                           ///< 离线阈值，默认 60ms
	uint8_t dma_buf[2][RC_DMA_MAX_SIZE] __aligned(32); ///< UART 双缓冲存储
	uint8_t dma_buf_idx;                               ///< 下一缓冲选择索引
	uint8_t frame[RC_FRAME_MAX_SIZE];                  ///< 解析线程积累的当前帧
	uint8_t frame_idx;                                 ///< 当前帧字节数，仅解析线程修改
	atomic_t rx_generation; ///< 重启或接收中断时递增，更新受状态锁保护
	bool rx_new_frame;      ///< 下一次成功入队必须携带新边界
	bool rx_wait_gap;       ///< 丢字节后等待真实帧间隙，UART 回调维护
	uint32_t last_feed_ms;  ///< 上次 RX_RDY 事件时间，单位 ms
	struct k_msgq rx_queue; ///< 按接收顺序保存字节及其元数据
	char rx_storage[RC_RX_QUEUE_DEPTH * sizeof(struct remote_rx_chunk)]; ///< 静态队列存储
};

/**
 * @brief 初始化一路遥控器并启动接收、心跳及按键状态机。
 * @param dev Zephyr 设备，config/data 分别为 remote_config/remote_data。
 * @retval 0 初始化成功。
 * @retval -ENODEV UART 未就绪。
 * @retval -ENOMEM 超过两路解析实例上限。
 * @return 其他负值沿用 UART 初始化返回值。
 */
int remote_init(const struct device *dev);

extern const struct remote_driver_api remote_api;

#endif /* REMOTE_INTERNAL_H_ */

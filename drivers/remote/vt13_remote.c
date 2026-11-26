/* Copyright (c) 2026 RobotPilots
 * SPDX-License-Identifier: Apache-2.0
 */
#define DT_DRV_COMPAT rp_vt13_remote

#include "remote_internal.h"

#define VT13_PACKET_SIZE 21
#define VT13_SOF0        0xA9
#define VT13_SOF1        0x53
#define VT13_CH_OFFSET   1024
#define VT13_CRC_LEN     (VT13_PACKET_SIZE - 2)

/**
 * @brief 计算 VT13 使用的反射 CRC16，初值 0xFFFF、多项式 0x8408。
 * @param data 待校验字节。
 * @param len 字节数。
 * @return 不做输出异或的 CRC16。
 */
static uint16_t vt13_crc16(const uint8_t *data, size_t len)
{
	uint16_t crc = 0xFFFF;

	for (size_t i = 0; i < len; i++) {
		crc ^= data[i];
		for (int bit = 0; bit < 8; bit++) {
			crc = (crc & 0x0001) ? ((crc >> 1) ^ 0x8408) : (crc >> 1);
		}
	}
	return crc;
}

/**
 * @brief 整帧终检：帧头 + CRC16
 *
 * @param frame 待检查的完整帧。
 * @param len 帧长度，单位字节。
 * @return 帧头和前 19 字节的 CRC 都匹配时返回 true。
 * CRC 字段小端存放在最后两字节，算法保持原反射 CRC16。
 */
static bool vt13_frame_check(const uint8_t *frame, size_t len)
{
	if (len != VT13_PACKET_SIZE || frame[0] != VT13_SOF0 || frame[1] != VT13_SOF1) {
		return false;
	}

	uint16_t expected =
		(uint16_t)frame[VT13_CRC_LEN] | ((uint16_t)frame[VT13_CRC_LEN + 1] << 8);

	return vt13_crc16(frame, VT13_CRC_LEN) == expected;
}

/* -------------------------------------------------------------------------
 * 解包
 * ------------------------------------------------------------------------- */

/**
 * @brief 提取 11bit 通道并去中位偏移。
 * @param raw 未屏蔽高位的协议通道值。
 * @return 去掉 1024 中位偏移后的通道值。
 */
static inline int16_t vt13_channel(uint16_t raw)
{
	return (int16_t)(raw & 0x07FF) - VT13_CH_OFFSET;
}

/**
 * @brief VT13 帧解析（原地写回）
 *
 * @param buf 完整 21 字节帧，长度及 CRC 已由公共核心检查。
 * @param info 驱动持锁保护的当前数据。
 *
 * 只覆盖本帧携带的信号量，跨帧状态由公共驱动核心保留。
 */
static void vt13_data_parse(const uint8_t *buf, rc_sensor_info_t *info)
{
	/* 摇杆通道 */
	info->ch0 = vt13_channel((uint16_t)(buf[2] | (buf[3] << 8)));
	info->ch1 = vt13_channel((uint16_t)((buf[3] >> 3) | (buf[4] << 5)));
	info->ch2 = vt13_channel((uint16_t)((buf[4] >> 6) | (buf[5] << 2) | (buf[6] << 10)));
	info->ch3 = vt13_channel((uint16_t)((buf[6] >> 1) | (buf[7] << 7)));

	/* 挡位切换开关：原始 0/1/2 = C/N/S，原样存 mode_switch。
	 *
	 * 不写进 s1：breeze 的档位枚举是 RC_SW_UP=1 / MID=3 / DOWN=2，
	 * 与 VT13 的 0/1/2 只在中位/下位巧合对应一半，直接映射会得到
	 * "1 变 UP、2 变 DOWN、3 永远等不到" 这种半对半错的结果，更难排查。
	 * 应用请读 mode_switch。s1/s2 仅适用于 DT7，在 VT13 中保持占位值 RC_SW_MID。
	 */
	info->mode_switch = (buf[7] >> 4) & 0x03;

	/* VT13 专有按键 */
	info->stop = (buf[7] >> 6) & 0x01;
	info->left_button = (buf[7] >> 7) & 0x01;
	info->right_button = buf[8] & 0x01;
	info->shutter = (buf[9] >> 4) & 0x01;

	/* 拨轮 */
	info->thumbwheel.value = vt13_channel((uint16_t)((buf[8] >> 1) | (buf[9] << 7)));

	/* 鼠标速度：有符号小端 16bit */
	info->mouse_vx = (int16_t)(buf[10] | (buf[11] << 8));
	info->mouse_vy = (int16_t)(buf[12] | (buf[13] << 8));
	info->mouse_vz = (int16_t)(buf[14] | (buf[15] << 8));

	/* 鼠标三键：手册声明各占 2bit，但值域只有 0/1。
	 * 只取低位，与 DT7 的 & 0x01 对齐——key_board_info_t 的状态机只认 0/1，
	 * 原样透传 2bit 会得到 2/3，switch 匹配不到、状态机静默不动。
	 */
	info->mouse_btn_l.value = buf[16] & 0x01;
	info->mouse_btn_r.value = (buf[16] >> 2) & 0x01;
	info->mouse_btn_m.value = (buf[16] >> 4) & 0x01;

	info->key_v = (uint16_t)(buf[17] | (buf[18] << 8));
}

static const struct remote_protocol vt13_protocol = {
	.frame_size = VT13_PACKET_SIZE,
	.dma_buf_size = 64,
	.frame_check = vt13_frame_check,
	.parse = vt13_data_parse,
};

#define REMOTE_INIT(inst)                                                                          \
	static struct remote_data remote_##inst##_data;                                            \
	static const struct remote_config remote_##inst##_config = {                               \
		.uart = DEVICE_DT_GET(DT_INST_PHANDLE(inst, uart)),                                \
		.protocol = &vt13_protocol,                                                        \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(inst, remote_init, NULL, &remote_##inst##_data,                      \
			      &remote_##inst##_config, POST_KERNEL, CONFIG_REMOTE_INIT_PRIORITY,   \
			      &remote_api);

DT_INST_FOREACH_STATUS_OKAY(REMOTE_INIT)

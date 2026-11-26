/* Copyright (c) 2026 RobotPilots
 * SPDX-License-Identifier: Apache-2.0
 */
#define DT_DRV_COMPAT rp_dt7_remote

#include "remote_internal.h"

#define DT7_PACKET_SIZE 18

/**
 * @brief 解码已组好的 18 字节 DT7 帧，仅更新本帧信号。
 * @param rx_buf 完整帧，长度由公共组帧核心保证。
 * @param info 驱动持锁保护的当前数据。
 */
static void rc_data_parse(const uint8_t *rx_buf, rc_sensor_info_t *info)
{
	/* Remote channels */
	info->ch0 = (rx_buf[0] | rx_buf[1] << 8) & 0x07FF;
	info->ch0 -= 1024;
	info->ch1 = (rx_buf[1] >> 3 | rx_buf[2] << 5) & 0x07FF;
	info->ch1 -= 1024;
	info->ch2 = (rx_buf[2] >> 6 | rx_buf[3] << 2 | rx_buf[4] << 10) & 0x07FF;
	info->ch2 -= 1024;
	info->ch3 = (rx_buf[4] >> 1 | rx_buf[5] << 7) & 0x07FF;
	info->ch3 -= 1024;

	/* Thumbwheel */
	info->thumbwheel.value = ((int16_t)rx_buf[16] | ((int16_t)rx_buf[17] << 8)) & 0x07ff;
	info->thumbwheel.value -= 1024;

	/* Switches */
	info->s1 = ((rx_buf[5] >> 4) & 0x000C) >> 2;
	info->s2 = (rx_buf[5] >> 4) & 0x0003;

	/* Mouse */
	info->mouse_vx = rx_buf[6] | (rx_buf[7] << 8);
	info->mouse_vy = rx_buf[8] | (rx_buf[9] << 8);
	info->mouse_vz = rx_buf[10] | (rx_buf[11] << 8);
	info->mouse_btn_l.value = rx_buf[12] & 0x01;
	info->mouse_btn_r.value = rx_buf[13] & 0x01;
	info->key_v = rx_buf[14] | (rx_buf[15] << 8);
}

static const struct remote_protocol dt7_protocol = {
	.frame_size = DT7_PACKET_SIZE,
	.dma_buf_size = 36,
	.frame_check = NULL,
	.parse = rc_data_parse,
};

#define REMOTE_INIT(inst)                                                                          \
	static struct remote_data remote_##inst##_data;                                            \
	static const struct remote_config remote_##inst##_config = {                               \
		.uart = DEVICE_DT_GET(DT_INST_PHANDLE(inst, uart)),                                \
		.protocol = &dt7_protocol,                                                         \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(inst, remote_init, NULL, &remote_##inst##_data,                      \
			      &remote_##inst##_config, POST_KERNEL, CONFIG_REMOTE_INIT_PRIORITY,   \
			      &remote_api);

DT_INST_FOREACH_STATUS_OKAY(REMOTE_INIT)

/* Copyright (c) 2026 RobotPilots
 * SPDX-License-Identifier: Apache-2.0
 */
#include <drivers/remote/remote.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(remote_app, LOG_LEVEL_INF);

#if defined(CONFIG_VT13_REMOTE)
#define REMOTE_NODE DT_NODELABEL(remote_vt13)
#else
#define REMOTE_NODE DT_NODELABEL(remote_dt7)
#endif
#if !DT_NODE_HAS_STATUS_OKAY(REMOTE_NODE)
#error "remote 节点未定义或禁用"
#endif

static const struct device *remote_dev; ///< 选定协议对应的遥控器设备

struct app_data {
	atomic_t last_receive_time; ///< 最近整帧通知时间，单位 ms
	atomic_t packet_count;      ///< 整帧处理通知次数，包含需应用检查的错误帧
};

static struct app_data my_app_data;

/**
 * @brief 解析线程中的数据通知；统计后立即返回，不持有回调快照。
 * @param dev 通知所属设备。
 * @param remote_info 仅本次回调有效的只读快照，实际业务须检查 err/is_online。
 * @param user_data 应用统计对象。
 */
static void remote_data_ready(const struct device *dev, const remote_info_t *remote_info,
			      void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(remote_info);
	struct app_data *data = user_data;
	atomic_set(&data->last_receive_time, (atomic_val_t)k_uptime_get_32());
	atomic_inc(&data->packet_count);
}

/**
 * @brief 检查设备并注册通知；接收、解析和按键节拍均由驱动自动启动。
 * @return 成功为 0，否则返回驱动错误码。
 */
static int remote_app_init(void)
{
	remote_dev = DEVICE_DT_GET(REMOTE_NODE);
	if (!device_is_ready(remote_dev)) {
		LOG_ERR("Remote device not ready");
		return -ENODEV;
	}
	return remote_set_data_ready_cb(remote_dev, remote_data_ready, &my_app_data);
}

/**
 * @brief 每 100ms 读取一个完整快照并显示，不承担组帧和按键更新。
 */
int main(void)
{
	if (remote_app_init() < 0) {
		return -1;
	}
	while (1) {
		remote_info_t remote_info;
		int ret = remote_read(remote_dev, &remote_info);
		if (ret < 0) {
			LOG_ERR("Failed to read remote: %d", ret);
			return ret;
		}
		const rc_sensor_info_t *info = &remote_info.info;
		printk("\033[2J\033[H");
		printk("==============================================\n");
#if defined(CONFIG_VT13_REMOTE)
		printk("              DJI VT13 RECEIVER               \n");
#else
		printk("              DJI DT7 RECEIVER                \n");
#endif
		printk("==============================================\n");

		if (!remote_info.is_online) {
			printk(" STATUS: OFFLINE\n");
		} else {
			printk(" STATUS: ONLINE   |  PACKETS: %-6u\n",
			       (uint32_t)atomic_get(&my_app_data.packet_count));
#if defined(CONFIG_VT13_REMOTE)
			printk(" UPTIME: %-8u |  MODE: %d (0=C 1=N 2=S)\n",
			       (uint32_t)atomic_get(&my_app_data.last_receive_time),
			       info->mode_switch);
#else
			printk(" UPTIME: %-8u |  S1: %d  S2: %d\n",
			       (uint32_t)atomic_get(&my_app_data.last_receive_time),
			       info->s1, info->s2);
#endif
			printk(" ERROR: %d\n", remote_info.err);
			printk("----------------------------------------------\n");
			printk(" [ RIGHT STICK ]  |  [ LEFT STICK ] \n");
			printk("  CH0 (X): %-6d |   CH2 (X): %-6d\n", info->ch0, info->ch2);
			printk("  CH1 (Y): %-6d |   CH3 (Y): %-6d\n", info->ch1, info->ch3);
			printk("----------------------------------------------\n");
			printk(" [ THUMBWHEEL ]   :  %-6d  (Steps: %d%d%d%d)\n",
			       info->thumbwheel.value, info->thumbwheel.step[0],
			       info->thumbwheel.step[1], info->thumbwheel.step[2],
			       info->thumbwheel.step[3]);
			printk("----------------------------------------------\n");
			printk(" [ MOUSE AXES ]   |  [ MOUSE BUTTONS ]\n");
			printk("  VX: %-6d      |   LEFT:  %d (Cnt: %d)\n", info->mouse_vx,
			       info->mouse_btn_l.value, info->mouse_btn_l.cnt);
			printk("  VY: %-6d      |   RIGHT: %d (Cnt: %d)\n", info->mouse_vy,
			       info->mouse_btn_r.value, info->mouse_btn_r.cnt);
#if defined(CONFIG_VT13_REMOTE)
			printk("  VZ: %-6d      |   MIDDLE: %d (Cnt: %d)\n", info->mouse_vz,
			       info->mouse_btn_m.value, info->mouse_btn_m.cnt);
#else
			printk("  VZ: %-6d      |\n", info->mouse_vz);
#endif
			printk("----------------------------------------------\n");
			printk(" [ KEYBOARD MAP ] Raw Vector: 0x%04X\n", info->key_v);
			printk("  W:%d S:%d A:%d D:%d | Q:%d E:%d R:%d F:%d | G:%d Z:%d X:%d "
			       "C:%d\n",
			       info->W.value, info->S.value, info->A.value, info->D.value,
			       info->Q.value, info->E.value, info->R.value, info->F.value,
			       info->G.value, info->Z.value, info->X.value, info->C.value);
			printk("  V:%d B:%d        | SHIFT:%d CTRL:%d\n", info->V.value,
			       info->B.value, info->Shift.value, info->Ctrl.value);
#if defined(CONFIG_VT13_REMOTE)
			printk("  STOP:%d L-BTN:%d R-BTN:%d SHUTTER:%d\n", info->stop,
			       info->left_button, info->right_button, info->shutter);
#endif
			printk("==============================================\n");
		}
		/* 低频显示可能漏掉只持续 1ms 的按键边沿。 */
		k_sleep(K_MSEC(100));
	}
	return 0;
}

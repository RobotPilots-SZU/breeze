# SPDX-License-Identifier: Apache-2.0

zephyr_library()

# 公共核心拥有 UART 接收、组帧线程、按键状态机、心跳和统一应用接口。
zephyr_library_sources(rc_common.c)
zephyr_library_sources_ifdef(CONFIG_DT7_REMOTE dt7_remote.c)
zephyr_library_sources_ifdef(CONFIG_VT13_REMOTE vt13_remote.c)

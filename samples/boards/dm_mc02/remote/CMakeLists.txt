cmake_minimum_required(VERSION 3.20)

set(BOARD damiao_mc02)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(remote)

list(APPEND DTC_BINDINGS_DIRS
    ${bindings_DIR}/remote
)

# 接收、组帧和按键更新由遥控器驱动自动维护。
target_sources(app PRIVATE src/main.c)

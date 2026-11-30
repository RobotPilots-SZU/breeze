board_set_flasher_ifnset(openocd)
board_set_debugger_ifnset(openocd)

include(${ZEPHYR_BASE}/boards/common/openocd-stm32.board.cmake)

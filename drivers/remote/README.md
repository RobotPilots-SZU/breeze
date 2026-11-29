# 遥控器驱动

DT7 和 VT13 使用同一套应用接口，声明在 [remote.h](../../include/drivers/remote.h) 中。驱动会自动接收、组帧、解析数据，并维护按键状态和在线状态。应用只需要获取设备、读取数据，按需注册数据回调。

## 接入设备

先在设备树中启用遥控器节点，让它的 `uart` 属性指向实际使用的串口，并配置好串口引脚、通信参数和 DMA。节点写法可参考示例的 [damiao_mc02.overlay](../../samples/boards/dm_mc02/remote/boards/damiao_mc02.overlay)。所选 UART 驱动需要支持异步接收。

在应用配置中启用驱动并选择协议，例如 DT7：

```ini
CONFIG_REMOTE=y
CONFIG_REMOTE_PROTOCOL_DT7=y
CONFIG_UART_ASYNC_API=y
```

使用 VT13 时，改为 `CONFIG_REMOTE_PROTOCOL_VT13=y`，并取消 DT7 的选择。当前一次构建只选择一种协议，协议必须与启用的设备树节点对应。

在应用初始化函数中获取遥控器设备，并检查是否就绪：

```c
#include <drivers/remote.h>
#include <zephyr/kernel.h>

const struct device *remote_dev = DEVICE_DT_GET(DT_NODELABEL(remote_dt7));
if (!device_is_ready(remote_dev)) {
    return -ENODEV;
}
```

`remote_dt7` 是示例中的遥控器节点名，VT13 对应 `remote_vt13`；自己的工程按设备树中的节点名替换。设备初始化由 Zephyr 完成，应用不需要额外启动解析线程或按键定时器。

## 读取当前数据

```c
int remote_read(const struct device *dev, rc_sensor_t *remote_info);
```

`remote_read()` 会立即复制当前状态，不等待下一帧。应用得到的是独立副本，修改它不会影响驱动。

```c
rc_sensor_t remote_info;
int ret = remote_read(remote_dev, &remote_info);

if (ret == 0 && remote_info.is_online && remote_info.err == NORMAL) {
    printk("CH0: %d\n", remote_info.info.ch0);
}
```

返回 `0` 表示数据读取成功，上电后尚未收到遥控帧时，也能成功读取数据，此时 `is_online` 为 `false`。

`rc_sensor_t` 是数据类型，其中常用的内容如下：

| 字段 | 含义 |
| --- | --- |
| `info` | 摇杆、拨轮、开关、键鼠数据及按键状态 |
| `is_online` | 当前是否在线 |
| `err` | 当前错误状态，见下表 |

| `err` | 含义 |
| --- | --- |
| `NORMAL` | 当前未报告错误，仍需单独判断在线状态 |
| `DEV_INIT_ERR` | 初始化失败；初始化失败时应先通过设备就绪检查或 API 返回值处理 |
| `DEV_DATA_ERR` | 本帧通道数据越界，不应将本帧输入用于业务控制 |
| `DEV_RX_ERR` | UART 接收恢复失败，驱动正在自动重试 |

读取接口和回调注册接口成功时均返回 `0`；`-EINVAL` 表示必要参数为空，`-ENODEV` 表示设备未就绪，`-ENOSYS` 表示设备未提供对应操作。读取接口的输出参数仅在返回 `0` 时使用。

## 注册数据回调

需要在收到一帧后处理数据时，可以注册回调；只轮询快照的应用可以不注册，但需要在获取到遥控器的值时立刻发给应用层时可使用，正常只需定时调用`remote_read`函数来实现获取遥控器数据；
这一块实用性不强，可以不使用；

```c
int remote_set_data_ready_cb(const struct device *dev,
                            remote_data_ready_cb_t cb,
                            void *user_data);
```

回调函数的形式为：

```c
void on_remote_data(const struct device *dev,
                    const rc_sensor_t *remote_info,
                    void *user_data);
```

定义回调后，通过 `remote_set_data_ready_cb(remote_dev, on_remote_data, user_data)` 注册，并检查返回值。`user_data` 会原样传给回调，不需要上下文时可传 `NULL`。完整用法见示例中的 `remote_data_ready()`、`remote_app_init()`。

- 回调在驱动的共享解析线程中执行，应尽快返回。耗时或阻塞操作交给应用自己的任务处理，否则会延迟其他帧和设备的处理。
- `remote_info` 指针仅在本次回调期间有效；需要保存数据时复制结构内容，不要保存这个指针。
- 回调中的数据也要检查 `is_online` 和 `err`。当前实现会通知通道越界的帧。
- 可以在回调中调用 `remote_read()`，也可以重新注册或取消回调。
- 再次注册会替换原回调和上下文。取消或替换时，已在派发或执行中的旧回调仍可能完成，旧 `user_data` 要保持有效。

取消回调：

```c
remote_set_data_ready_cb(remote_dev, NULL, NULL);
```

取消回调不会停止接收；注册前的历史帧不会补发。回调也不会通知按键状态的每次变化或掉线事件，需要最新状态时仍通过 `remote_read()` 获取。两个 API 均可在线程或普通中断上下文调用。

## 使用摇杆、开关和按键

摇杆读取 `info.ch0` 到 `info.ch3`，正常范围是 `-660` 到 `660`。DT7 的两个开关读取 `s1`、`s2`，使用 `RC_SW_UP`、`RC_SW_MID`、`RC_SW_DOWN` 判断；VT13 的挡位读取 `mode_switch`，原始值为 `0=C`、`1=N`、`2=S`。

按实际选用的遥控器使用对应字段，驱动不提供功能检测：

| 字段 | 适用遥控器 |
| --- | --- |
| `s1`、`s2` | 仅 DT7；VT13 中固定为占位值 `RC_SW_MID` |
| `mode_switch` | 仅 VT13；DT7 中固定为占位值 `0` |
| `mouse_btn_m` | 仅 VT13；DT7 中 `value` 为 `0`，`status` 为 `KEY_BOARD_RELEASE` |
| `stop`、`left_button`、`right_button`、`shutter` | 仅 VT13；DT7 中固定为 `0` |

不适用字段中的占位值不代表真实输入。其他字段说明见 [remote.h](../../include/drivers/remote.h)。

应用直接访问结构成员即可，不再提供成员访问快捷宏。需要读取原始键盘位图 `key_v` 时，使用 `rc_key_mask_t` 中的 `RC_KEY_*` 枚举，例如 `(info.key_v & RC_KEY_W) != 0` 判断 W 是否按下；`key_v` 本身仍为 `uint16_t`。

键鼠按键可以直接读取 `value` 和 `status`，例如 `info.W.value`、`info.W.status`：

- `value` 为 `0` 或 `1`，表示松开或按下；`KEY_BOARD_RELEASE` 表示已松开。
- `KEY_BOARD_SHORT_PRESS` 表示正在按住、尚未达到长按阈值，并非松开后只触发一次的事件。
- `KEY_BOARD_LONG_PRESS` 在达到阈值后持续保持，业务若只需执行一次，要自行记录是否已经处理。
- `KEY_BOARD_RELEASE_TO_PRESS` 和 `KEY_BOARD_PRESS_TO_RELEASE` 是按下、松开边沿，只维持一个约 1ms 的更新周期。低频轮询和逐帧回调都不保证捕获边沿。

驱动每 1ms 推进按键状态机，离线时暂停。`cnt` 和 `cnt_max` 的单位为 ms，分别表示累计按住时长和长按阈值；计数到阈值后保持不再增长。`tt1`、`tt2`、`ttp` 为保留字段，固定为 `0`；`mouse_z` 当前也未实现滤波，不应当作有效滤波结果使用。

## 掉线和 UART 恢复

默认约 60ms 没有解析到新帧后，`is_online` 变为 `false`。驱动会保留最后一帧的数据，因此业务必须先判断在线和错误状态，不能仅凭摇杆或按键值决定动作。

如果关控后接收机停止发送数据，只会进入离线状态，UART 继续等待接收。只有底层接收被停止或禁用时才进入恢复流程：恢复失败会报告 `DEV_RX_ERR`，按 1ms 节拍提交异步重试；恢复成功后仍等待新帧再转在线。应用不需要自行复位 UART。

## 完整示例

仓库内的 [remote sample](../../samples/boards/dm_mc02/remote/) 已演示设备获取、回调注册和快照显示：

- [src/main.c](../../samples/boards/dm_mc02/remote/src/main.c)：`remote_app_init()` 获取设备并注册回调，`remote_data_ready()` 更新应用统计，`main()` 每 100ms 读取快照并显示。
- [boards/damiao_mc02.overlay](../../samples/boards/dm_mc02/remote/boards/damiao_mc02.overlay)：遥控器节点和 UART 绑定。
- [prj.conf](../../samples/boards/dm_mc02/remote/prj.conf)：协议和板级配置参考。其中的 `CONFIG_UART_STM32_FIX` 在当前工作区没有定义，构建时需根据工程实际可用的 UART 驱动调整。

示例的 100ms 读取周期用于显示数据；按键边沿的处理周期应结合前面的状态说明另行安排。

## 数据解析线程在哪里创建

解析线程在驱动的 [rc_common.c](rc_common.c) 中创建，找到下面这段代码即可：

```c
K_THREAD_DEFINE(rc_parse_thread, RC_PARSE_THREAD_STACK_SIZE, rc_parse_thread_fn,
                NULL, NULL, NULL, RC_PARSE_THREAD_PRIO, 0, 0);
```

启用遥控器驱动后，Zephyr 会在系统启动时自动启动这个线程，入口是 `rc_parse_thread_fn()`。线程栈大小为 2048 字节，优先级为 7，配置在 [remote_internal.h](remote_internal.h) 中。所有遥控器设备共用这一个解析线程，各设备的接收队列和数据状态分别保存。

收到数据后的处理顺序是：

1. UART 回调把收到的字节复制到对应设备的接收队列，并通知解析线程。
2. 解析线程被唤醒，通过 `rc_parser_drain()` 拼出完整帧，再交给 `rc_parser_handle_frame()` 校验、解码并更新数据；如果注册了应用回调，也在这里调用。
3. 队列处理完后，线程继续等待下一次通知，不会一直循环占用 CPU。
4. 目前使用的线程栈大小是`2048`，后续科测试`1024`是否能够满足该线程使用；
5. 使用数据回调回增加线程栈的使用，请确保在使用数据回调时预留更大空间的线程栈；

应用不需要另外创建组帧或解析线程，按需调用 `remote_read()` 即可。`remote_read()` 只复制驱动已经维护好的状态，不负责解析数据。每 1ms 的按键更新和在线状态检查由驱动定时器完成，与这个解析线程分开运行。

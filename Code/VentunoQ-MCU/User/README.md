# VentunoQ 固件

所有预设默认关闭 VOFA+。需要 UART7 调试或故障应急输出时，将 `User/Config/communication_config.h` 中的 `ENABLE_VOFA` 改为 `1`，重新编译并烧录。下文的串口调试数据以开启时为准。

## 运行入口

ThreadX 在 Core/Src/app_threadx.c 中初始化应用。正常模式下，IMU 和底盘各按 250 Hz 运行。底盘线程读取上一轮反馈，按 1、4、2、5、3、6 的顺序轮询六个电机。故障时的全电机零力矩发送仍由底盘线程执行。

| 功能 | 入口 |
|---|---|
| 板载 LED、USB CDC 生命周期 | User/App/app_status.c |
| IMU 采集和探测阶段 | User/App/app_imu.c |
| 控制周期、快照和故障清零 | User/App/app_chassis.c |
| USART3、UART5 HAL 收发及错误回调 | User/BSP/uart_callbacks.c |
| UART5 FIFO、回显、超时与中止 | User/BSP/motor_bus.c |
| USART6 直接中断、手柄快照 | User/BSP/xbox_uart.c |
| Xbox 帧解析、按键策略 | User/Devices/Xbox/xbox_receiver.c、User/Control/xbox.c |
| VOFA+ 任务、UART7 发送、JustFloat 编码 | User/App/app_vofa.c、User/BSP/vofa_uart.c、User/Protocol/vofa_protocol.c |
| VOFA+ CH12 至 CH27 的字段顺序 | User/Control/diagnostics.h |

VOFA+ 任务优先级为 15，正常模式以 20 Hz 读取 IMU 和电机快照。回环模式在测试结果就绪后发送。故障诊断保留独立的 UART7 应急输出。

User/Config 下的 robot_config.h 管理机构参数、安装方向和电机顺序，control_config.h 管理控制周期与动作参数，safety_config.h 管理保护阈值，communication_config.h 管理通信时限与输出频率，balance_gains.h 保存 LQR 系数。修改频率时也要复核按帧或轮次计数的保护窗口。

## 构建与测试

在工程根目录运行，固件构建使用 CMake、Ninja 和 Arm GNU 工具链。主机测试使用 PowerShell 和本机 GCC。

~~~powershell
cmake --preset Debug
cmake --build --preset Debug
./Tests/run_control_tests.ps1
~~~

| 预设 | 功能 |
|---|---|
| Debug、Release | 正常底盘控制，ROS2 CDC，28 通道 JustFloat |
| ImuPolled | 电机只发零力矩，12 通道 JustFloat |
| ImuProbe | IMU 分阶段探测，6 通道 JustFloat |
| UART5Loopback | UART5 回环测试，接线前隔离外部驱动器 |

默认测试包含模拟 UART 回调及电机总线测试，Tests/fakes 只供主机测试使用。若同级目录存在 ../old/STM32H723.WheeLeg.Unitree，可运行 ./Tests/run_control_tests.ps1 -Legacy 追加原 ROS2 编解码及 40 组算法对照。

上板复核时先运行 ImuPolled，观察 motor_stats、motor_echo 和 imu_stats。正常模式下再检查 motor_round_us、motor_max_us、motor_missed、xbox_rx 和 VOFA+ 通道顺序。主机模拟无法验证真实中断延迟和总线时序。

## WS2812 状态灯

在 `User/Config/led_config.h` 修改 `ENABLE_WS2812`（1 开启，0 关闭）和 `LED_BRIGHTNESS`（默认 230/255，约 90%）。PE14 接灯板 DIN，灯板与主控共地。先用 ImuPolled 检查蓝色呼吸，正常固件上电会自动标定。板载 LED 和蜂鸣器独立运行。

灯珠从 DIN 端算起。两侧为第 1、2、7、8 颗，中间为第 3～6 颗。

| 状态 | 两侧 | 中间 |
|---|---|---|
| 等待标定 | 黄呼吸 | 黄呼吸 |
| 标定中 | 橙闪 | 橙闪 |
| READY | 绿呼吸 | 绿呼吸 |
| Xbox 控制 | 蓝 | 绿 |
| ROS2 控制 | 紫 | 绿 |
| 站立失去控制源 | 黄闪 | 蓝 |
| 软停 | 橙呼吸 | 橙呼吸 |
| 底盘故障 | 红快闪 | 红快闪 |
| 急停 | 红常亮 | 红常亮 |
| 专用诊断预设 | 蓝呼吸 | 蓝呼吸 |

`app_led.c` 在状态线程中每 20 ms 更新，常亮时每秒补发一次。`ws2812.c` 使用 TIM1_CH4 PWM 和 TIM1_UP 中断（优先级 7），不使用 DMA。每帧触发 193 次更新中断，结束后停止 TIM1 并保持低电平。发送耗时异常时在下个刷新周期补发。按 WS2812B-V5 设置，每帧 192 位 GRB，位周期 1.248 μs，0/1 高电平分别为 0.32/0.64 μs。用示波器检查 PE14，并观察 `ws2812_frames`、`ws2812_errors` 和 `motor_missed`。如果处理器停机，灯板可能保持最后一帧，不能据此判断动力是否已切断。

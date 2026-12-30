# VentunoQ 轮腿机器人底盘固件

VentunoQ 在 STM32H5F5 上运行 ThreadX，通过六轴 IMU 和六台宇树电机的反馈，以 250 Hz 执行轮腿平衡控制。底盘支持自动标定、站立、行驶和软停，可由 Xbox 手柄或上位机 ROS2 桥接节点控制。

> **首次上板请先使用 `ImuPolled`。** `Debug` 和 `Release` 在上电或复位后会自动标定，髋电机会主动运动，无需手柄或上位机指令。烧录前固定机身，让腿和轮悬空，清空机构活动范围，准备独立动力断电开关。
>
> **停止发包、拔掉 USB 或手柄掉线都不能保证卸力。** 站立时底盘可能继续保持平衡。正常结束测试应主动请求软停并确认卸力。遇到危险时直接切断动力。

## 构建固件

在包含 `VentunoQ.ioc` 和 `CMakePresets.json` 的仓库根目录执行命令。需要 CMake 3.22 或更高版本、Ninja 和 Arm GNU 工具链，确保终端能找到 `arm-none-eabi-gcc`。

```powershell
cmake --preset ImuPolled
cmake --build --preset ImuPolled
```

输出位于 `build/ImuPolled/`，包括调试用的 `VentunoQ.elf` 和烧录用的 `VentunoQ.hex`、`VentunoQ.bin`。切换固件时，将两条命令中的预设名一起替换，并核对烧录文件所在目录。

| 预设 | 用途 | 电机行为或接线要求 |
| --- | --- | --- |
| `ImuPolled` | 首次检查 IMU 和六台电机通信 | 50 Hz 轮询，只发零力矩，不响应站立请求 |
| `ImuProbe` | 分阶段排查 IMU 通信 | 用于 IMU 探测，不运行底盘闭环 |
| `UART5Loopback` | 检查 UART5 收发 | 回环接线前先隔离外部驱动器 |
| `Debug` / `Release` | 正常底盘控制，支持 Xbox 和 ROS2 | 自动标定，满足条件后可请求站立 |

## 首次上板

1. **断电核对接线。** 对照下表确认串口、电机 ID 和共地。核对 [机构参数与安装方向](User/Config/robot_config.h)，确保四个髋关节与机械限位留有间隙。
2. **用 `ImuPolled` 验证反馈。** 观察调试变量 `imu_stats`、`motor_stats` 和 `motor_echo`。逐台确认反馈 ID、编码器方向、温度、错误和超时位。IMU 无响应时按 [IMU 联调](IMU联调.md) 分阶段排查。
3. **在保护架上验证自动标定。** 先确认电机自身的通信超时保护有效，再烧录正常固件。复位后保持机构活动范围无人，等待标定完成。默认灯板显示绿色呼吸表示进入 `READY`，此时尚未站立。
4. **先测静止平衡，再测运动。** 保持防跌落保护，按下文选择一种控制方式。观察 `motor_round_us`、`motor_max_us` 和 `motor_missed`，检查轮询耗时和漏周期情况。起立失败时按 [底盘联调](底盘联调.md) 检查姿态、反馈和保护条件。

### 硬件接口

| 设备 | 接口 | 配置 |
| --- | --- | --- |
| 达妙 DM-IMU-L1 | USART3 | 1 Mbps，设备 ID 1 |
| 宇树电机 | UART5，自动换向 RS485 | 4 Mbps，左前髋、左后髋、左轮为 ID 1～3，右侧依次为 ID 4～6 |
| Xbox 接收器 | USART6 | 115200 baud，PE12 接收 |
| ROS2 桥接节点 | USB CDC | 正常固件收发二进制帧，诊断预设输出文本心跳 |
| VOFA+ | UART7 | 230400 baud，JustFloat，默认关闭 |
| WS2812 灯板 | PE14，TIM1_CH4 | 接灯板 DIN，8 颗灯珠，默认开启 |

## 控制与停机

### Xbox 手柄

进入 `READY` 至少 500 ms 后，松开按键、摇杆回中，再按 Xbox 中央键请求站立。由手柄控制时，再按一次中央键请求软停。站立请求未被接受时，排除原因后松开再按，持续按住不会重试。

同时按下 **LB + RB + A** 请求急停并锁定，ROS2 控制期间也有效。已完成标定时，三键全部松开后再次同按可解锁回到 `READY`。标定前或标定中急停需要复位，复位会重新启动标定流程。

### ROS2 上位机

ROS2 节点运行在上位机，MCU 通过 USB CDC 交换二进制帧。接入前先阅读 [帧格式、字段单位与示例](USB_CDC_ROS2.md)。

- **只读监控**时只接收遥测，目标频率为 50 Hz。发送全零指令会请求软停，即使当前由手柄控制。
- **起立或接管**只需一帧有效的 `ENABLE`，速度为零也会生效。持续运动建议以 20～50 Hz 发送指令。
- **结束测试**时主动发送 `STOP`。站立期间指令超时后，底盘会将目标速度置零并保持平衡。软停过程中机身可能下降，起立初期请求软停还可能立即卸力，需保持支撑。

## 项目目录结构

以下以 Git 仓库根目录为起点，列出主要源码、工程配置和联调文档。日常开发从 [User/](User/) 开始，排查上电初始化或中断问题时再查看 [Core/](Core/)。

```text
VentunoQ/
├── User/                         # 机器人应用代码
│   ├── App/                      # ThreadX 任务、底盘调度、IMU 采集与状态提示
│   ├── Control/                  # 底盘状态机、平衡算法、手柄逻辑与控制权切换
│   ├── Config/                   # 机构参数、LQR 系数、保护阈值与功能开关
│   ├── Devices/                  # 设备数据帧解析与指令编码
│   │   ├── DM_IMU/               # 达妙惯性测量单元
│   │   ├── Unitree/              # 宇树电机
│   │   └── Xbox/                 # 手柄接收器
│   ├── BSP/                      # 板级驱动、串口中断、RS485 电机总线与灯板
│   ├── Protocol/                 # ROS2 二进制帧与 VOFA+ JustFloat 编解码
│   └── README.md                 # 任务入口、调试变量与状态灯说明
├── Core/
│   ├── Inc/                      # 板级引脚定义、HAL 与 ThreadX 配置头文件
│   └── Src/                      # main 入口、外设初始化、中断与 ThreadX 启动
├── AZURE_RTOS/App/               # Azure RTOS 初始化与内存配置
├── USBX/                         # USB 设备描述符、CDC 应用与目标平台配置
├── Drivers/                      # CMSIS 与 STM32H5 HAL 驱动
├── Middlewares/ST/               # ThreadX 和 USBX 中间件源码
├── Tests/                        # 主机测试用例与 run_control_tests.ps1
│   └── fakes/                    # 主机测试使用的模拟外设与系统接口
├── cmake/                        # 交叉编译工具链与 CubeMX 构建配置
├── CMakeLists.txt                # 固件目标、源码清单与构建选项
├── CMakePresets.json             # 构建预设与输出目录
├── VentunoQ.ioc                  # STM32CubeMX 工程配置
├── startup_stm32h5f5xx.s         # 启动代码与中断向量表
├── STM32H5F5xx_FLASH.ld          # Flash 链接脚本
├── STM32H5F5xx_RAM.ld            # RAM 链接脚本
├── IMU联调.md                    # IMU 探测与通信排查
├── 底盘联调.md                   # 电机标定、站立测试与故障定位
├── USB_CDC_ROS2.md               # 上位机控制指令与遥测协议
├── USB_CDC_调试记录.md           # USB CDC 调试过程与排查记录
└── build/                        # 本地生成的固件与测试程序，Git 已忽略
```

## 代码导航

[ThreadX 初始化](Core/Src/app_threadx.c) 启动应用任务。正常模式下，[IMU 任务](User/App/app_imu.c) 和 [底盘任务](User/App/app_chassis.c) 各以 250 Hz 运行，错开半个周期。每轮底盘任务读取 IMU 快照和上一轮电机反馈，处理控制请求，计算力矩，再按 `1 → 4 → 2 → 5 → 3 → 6` 轮询电机，保存下一轮所需的反馈。

| 要查看或修改的内容 | 入口 |
| --- | --- |
| 标定、站立、软停与故障状态机 | [chassis.c](User/Control/chassis.c) · [保护阈值](User/Config/safety_config.h) |
| 平衡控制、腿部运动学与力矩计算 | [balance.c](User/Control/balance.c) · [LQR 系数](User/Config/balance_gains.h) · [控制参数](User/Config/control_config.h) |
| 手柄按键、ROS2 接管和超时 | [xbox.c](User/Control/xbox.c) · [control_source.c](User/Control/control_source.c) |
| 电机总线与串口回调 | [motor_bus.c](User/BSP/motor_bus.c) · [uart_callbacks.c](User/BSP/uart_callbacks.c) |
| USB CDC 通信 | [协议编解码](User/Protocol/ros2_protocol.c) · [USB 调试记录](USB_CDC_调试记录.md) |
| 状态灯与调试输出 | [灯板配置](User/Config/led_config.h) · [通信配置](User/Config/communication_config.h) · [灯效和诊断通道](User/README.md) |

需要 VOFA+ 时，将 `User/Config/communication_config.h` 中的 `ENABLE_VOFA` 改为 `1`，重新构建并烧录。修改控制频率时，同步复核按帧数或轮次计数的保护窗口。

## 主机测试

在 PowerShell 中使用本机 GCC（`gcc`）运行测试，无需连接硬件。

```powershell
./Tests/run_control_tests.ps1
```

默认测试覆盖 IMU 和电机协议、串口异常恢复、控制权切换、底盘状态机、VOFA+ 和 WS2812。若本地同时保留了旧工程 `../old/STM32H723.WheeLeg.Unitree/`，可追加旧版 ROS2 编解码和 40 组几何、LQR、雅可比矩阵对照测试。

```powershell
./Tests/run_control_tests.ps1 -Legacy
```

主机测试使用模拟外设。实际中断延迟、RS485 时序、电机方向和整机平衡仍需上板验证。

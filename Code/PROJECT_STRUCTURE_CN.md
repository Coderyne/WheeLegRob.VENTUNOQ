# VentunoQ 项目目录结构

[English](PROJECT_STRUCTURE_EN.md)

`Code/` 包含四个交付目录，分别提供 Xbox 接收器固件、MCU 烧录工具与备份、轮腿底盘固件，以及在 VentunoQ 的 Linux MPU 上运行的应用。文中的目录和文件路径均相对于 `Code/`，归档内路径在对应小节中单独列出。

```text
Code/
├── ESP32C3/
│   └── ESP32_connect_Xbox/
├── Flash2MCU/
├── VentunoQ-MCU/
└── VentunoQ-MPU/
    ├── QT_Dev.tar.gz
    ├── ROS_Dev.tar.gz
    └── VoiceAssistant.tar
```

## ESP32C3 — Xbox 手柄接收器

工程位于 [ESP32C3/ESP32_connect_Xbox/](ESP32C3/ESP32_connect_Xbox/)。ESP32-C3 通过 BLE 接收 Xbox 手柄输入，经 UART 向底盘 MCU 发送摇杆、扳机和按键数据，并可接收振动触发。

| 文件或目录 | 内容 |
|---|---|
| [platformio.ini](ESP32C3/ESP32_connect_Xbox/platformio.ini) | PlatformIO 板卡、框架和依赖配置 |
| [src/main.cpp](ESP32C3/ESP32_connect_Xbox/src/main.cpp) | 固件入口，处理 BLE 连接和串口收发 |
| [src/](ESP32C3/ESP32_connect_Xbox/src/) | 手柄通知解析、BLE 驱动和 HID 振动报告 |
| `include/`、`lib/`、`test/` | PlatformIO 头文件、库和测试目录 |

板卡配置和编译上传见 [ESP32-C3 README](ESP32C3/ESP32_connect_Xbox/README_CH.md)。11 字节帧格式、校验和及断连行为见 [Xbox 串口协议](ESP32C3/ESP32_connect_Xbox/SERIAL_PROTOCOL_CH.md)。

## Flash2MCU — MCU 烧录与备份

| 文件或目录 | 内容 |
|---|---|
| [flash_tui.py](Flash2MCU/flash_tui.py) | 基于 OpenOCD 的终端烧录工具，可选择 BIN、ELF 或 HEX 固件 |
| [ros2_cdc.py](Flash2MCU/ros2_cdc.py) | 底盘 USB CDC 遥测读取、控制指令测试和离线自检工具 |
| `Flash2MCU/mcu_flash_full.bin` | 4 MiB MCU Flash 整片备份，与 `mcu-backup/` 内同名文件的 SHA-256 一致 |
| [mcu-backup/](Flash2MCU/mcu-backup/) | 整片备份、Bootloader 和应用区的分区备份，以及 [备份说明](Flash2MCU/mcu-backup/README.md) |
| [arduino-app-cli 使用手册](Flash2MCU/arduino-app-cli-manual_CH.md) | Arduino App Lab 的 App 生命周期、日志和系统管理命令 |

自研底盘固件从 `VentunoQ-MCU/` 构建，烧录工具和恢复镜像位于 `Flash2MCU/`。Arduino App Lab 工作流参见本目录的 CLI 手册。

## VentunoQ-MCU — STM32 底盘固件

底盘固件运行在 STM32H5F5 上，通过 ThreadX 调度 IMU 采集、电机通信和平衡控制。它通过 UART 接收 ESP32-C3 的 Xbox 输入，通过 USB CDC 与 Linux MPU 上的 ROS 2 桥接节点交换指令和遥测。

| 文件或目录 | 内容 |
|---|---|
| [User/](VentunoQ-MCU/User/) | 应用任务（`App/`）、底盘状态机和平衡控制（`Control/`）、参数（`Config/`）、设备与板级驱动（`Devices/`、`BSP/`）和通信协议（`Protocol/`） |
| [Core/](VentunoQ-MCU/Core/) | MCU 启动入口、外设初始化、中断和 ThreadX 启动 |
| `AZURE_RTOS/`、`USBX/`、`Drivers/`、`Middlewares/` | RTOS 初始化、USB CDC 设备、STM32 驱动和中间件 |
| [Tests/](VentunoQ-MCU/Tests/) | 主机回归测试、模拟外设、USB CDC 测试脚本和 UART5 回环测试 |
| `VentunoQ.ioc`、`CMakeLists.txt`、`CMakePresets.json`、`cmake/` | STM32CubeMX 工程配置、CMake 构建入口、预设和交叉编译工具链 |

构建和首次上板见 [底盘固件 README](VentunoQ-MCU/README_CH.md)。通信与状态显示分别见 [USB CDC ROS2 协议](VentunoQ-MCU/USB_CDC_ROS2_CH.md) 和 [WS2812 灯效表](VentunoQ-MCU/WS2812_LED_CH.md)。

## VentunoQ-MPU — Linux 上位机应用

本目录交付三个归档。下表的路径以各归档解包后的目录为起点。

| 归档 | 解包后目录 | 入口与用途 |
|---|---|---|
| [ROS_Dev.tar.gz](VentunoQ-MPU/ROS_Dev.tar.gz) | `ROS_Dev/wheel_legged_-ros2/` | ROS 2 Jazzy 工作空间。入口为 `start.sh`，使用说明在 `README.md`。 |
| [QT_Dev.tar.gz](VentunoQ-MPU/QT_Dev.tar.gz) | `QT_Dev/emotion_display/` | PySide6 全屏表情屏。入口为 `main.py`，`gif_source/` 保存 GIF，`fifo_handler.py` 处理命名管道命令。 |
| [VoiceAssistant.tar](VentunoQ-MPU/VoiceAssistant.tar) | `VoiceAssistant/` | 语音助手，包含唤醒词检测、语音识别、云端模型对话和语音播报。入口为 `main.py`，服务管理见 `service.sh`，配置示例见 `config.example.json`。 |

ROS 2 工作空间的 `src/` 包含 `stm32_bridge`（底盘 USB CDC）、`wheel_foot_nav`（建图与导航）、`perception`（感知）、`mqtt_bridge`（MQTT 桥接）、`region_manager`（区域管理）、`patrol_manager`（巡逻管理）和 `system_monitor`（系统监控）。同级的 `ldlidar_ros2_ws/` 提供激光雷达工作空间，`web/` 提供 Web 仪表盘。

语音助手的 `voice_assistant/`、`models/` 和 `web/` 分别存放应用模块、语音模型和 Web 控制台。启用表情屏联动时，语音助手通过命名管道 `/tmp/gif_cmd` 向表情屏发送表情和文字。

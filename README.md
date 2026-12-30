# 基于 Arduino Ventuno Q 的双轮轮足机器人

这台机器人用四台髋关节电机调节两条腿的姿态和长度，用两台轮电机驱动车轮。底盘根据六轴 IMU 和电机反馈，以 250 Hz 计算平衡控制所需的力矩。机器人可自动标定、起立、保持平衡、行驶和软停，既可用 Xbox 手柄遥控，也可通过 ROS 2 接收运动指令。

| 正面与表情屏 | 侧面与腿部连杆 |
|:---:|:---:|
| ![机器人正面，显示屏位于两腿上方](Pic/IMG20261229001017.jpg) | ![机器人侧面，可见髋关节、连杆和车轮](Pic/IMG20261229001030.jpg) |

[观看运行演示](Pic/运行演示.mp4) · [查看整机与装配照片](Pic/) · [主要器件清单](主要器件清单.xlsx)

## 系统如何协同工作

Ventuno Q 上的 STM32H5F5 微控制器（MCU）负责实时平衡和电机控制，运行 Linux 的应用处理器（MPU）负责 ROS 2 导航、感知和人机交互。手柄通过独立的 ESP32-C3 接入底盘，可以单独完成遥控测试。

```text
Xbox 手柄 ── BLE ──▶ ESP32-C3 ── UART ──▶ STM32H5F5 ◀── USB CDC ──▶ Linux MPU
                                             ▲  ↕                  ROS 2
                                           IMU  六台电机           导航与感知
```

- **手柄遥控**　ESP32-C3 将摇杆、扳机和按键状态打包成 11 字节串口帧，约每 10 ms 发送一次。底盘固件处理起立、行驶、软停和急停请求。
- **导航与感知**　ROS 2 的 `stm32_bridge` 向底盘发送运动指令，接收姿态、速度和腿部状态等遥测数据。上位机工作空间还包含激光建图、Nav2 导航、多点巡逻、人体跟随和 Web 仪表盘。
- **语音与显示**　语音助手支持唤醒、语音识别、云端模型对话和语音播报。开启屏幕联动后，助手通过命名管道 `/tmp/gif_cmd` 向 Qt 表情屏发送表情切换指令和对话文字。

## 项目结构

```text
交付/
├── Code/                         固件、上位机应用与烧录工具
│   ├── ESP32C3/                  Xbox 蓝牙手柄接收器
│   ├── Flash2MCU/                MCU 烧录工具、备份镜像与串口测试脚本
│   ├── VentunoQ-MCU/             STM32 底盘控制工程
│   └── VentunoQ-MPU/             ROS 2、Qt 表情屏和语音助手归档
├── Machine/                      机械设计与加工资料
│   ├── SolidWorks/               总装、子装配体与零件
│   └── STEP/                     CNC、3D 打印和钣金加工文件
├── PCB/                          电路设计与制板资料
│   ├── VENTUNOQ MCU拓展板/
│   ├── 分电板/
│   └── 电子开关/
├── Pic/                          实物照片与运行演示视频
└── 主要器件清单.xlsx             电子器件、线缆和五金件
```

## 硬件与加工资料

整机采用六台宇树 M8010 电机、两只 6.5 英寸实心轮胎、达妙 BMI088 IMU 模块和 7 英寸 IPS 触摸屏。器件清单将海康机器人双目深度相机、HAOKAI 阵列麦克风和乐动 LD-06 激光雷达列为选装件。准备感知、语音或建图功能时，可按需要核对相应外设和线缆。

| 任务 | 从这里开始 |
|---|---|
| 查看整机装配关系 | 用 SolidWorks 打开 [总装2.0.SLDASM](Machine/SolidWorks/总装2.0.SLDASM)，保留同目录中的引用零件和子装配体。 |
| 准备 CNC 加工 | [CNC 零件](Machine/STEP/CNC/)包括腿部连杆、固定板和支撑件。[加工数量表](Machine/STEP/CNC/加工数量.txt)按 6061 铝合金和 T300 碳纤维列出材料与件数。 |
| 准备 3D 打印 | [打印件](Machine/STEP/3D/)包括电池快拆板、轮毂支撑件、灯罩和握把盖板。[打印数量表](Machine/STEP/3D/打印数量.txt)建议使用 PETG。 |
| 准备钣金加工 | 查看[握把模型](Machine/STEP/钣金/握把.STEP)和[加工数量](Machine/STEP/钣金/加工数量.txt)。 |
| 制板与配料 | [MCU 拓展板](PCB/VENTUNOQ%20MCU拓展板/)、[分电板](PCB/分电板/)和[电子开关](PCB/电子开关/)各自包含工程文件、原理图、PCB 图、Gerber 压缩包和板级 BOM。 |

## 软件入口

| 模块 | 工程入口与文档 |
|---|---|
| 底盘固件 | [构建与首次上板](Code/VentunoQ-MCU/README_CN.md) · [底盘控制代码](Code/VentunoQ-MCU/User/Control/) · [配置参数](Code/VentunoQ-MCU/User/Config/) · [状态灯说明](Code/VentunoQ-MCU/WS2812_LED_CN.md) |
| Xbox 接收器 | [PlatformIO 工程说明](Code/ESP32C3/ESP32_connect_Xbox/README_CN.md) · [串口帧格式](Code/ESP32C3/ESP32_connect_Xbox/SERIAL_PROTOCOL_CN.md) |
| 烧录与恢复 | [OpenOCD 烧录工具](Code/Flash2MCU/flash_tui.py) · [MCU 备份说明](Code/Flash2MCU/mcu-backup/README.md) · [Arduino App CLI 手册](Code/Flash2MCU/arduino-app-cli-manual_CN.md) |
| 上下位机联调 | [USB CDC 控制与遥测协议](Code/VentunoQ-MCU/USB_CDC_ROS2_CN.md) · [串口测试脚本](Code/Flash2MCU/ros2_cdc.py) |

[Linux 上位机应用](Code/VentunoQ-MPU/)按三个归档交付。解包后可从下列路径进入各工程，具体依赖和启动参数见各自目录中的 `README.md`。

| 归档 | 解包后的程序入口 |
|---|---|
| `ROS_Dev.tar.gz` | `ROS_Dev/wheel_legged_-ros2/start.sh` |
| `QT_Dev.tar.gz` | `QT_Dev/emotion_display/main.py` |
| `VoiceAssistant.tar` | `VoiceAssistant/main.py`，服务管理脚本为 `VoiceAssistant/service.sh` |

各代码包的子目录和 ROS 2 功能包说明见[中文代码目录索引](Code/PROJECT_STRUCTURE_CN.md)或[英文代码目录索引](Code/PROJECT_STRUCTURE_EN.md)。

## 首次上板与联调

> **先固定机身，让双腿和车轮悬空，清空机构活动范围，并准备独立的动力断电开关。** 正常固件 `Debug` 和 `Release` 会在上电或复位后自动标定，髋关节会主动运动。

1. **核对接线和反馈。** 按[底盘固件说明](Code/VentunoQ-MCU/README_CN.md)检查电机 ID、接口和安装方向。首次使用 `ImuPolled` 预设，以零力矩指令检查 IMU 和六台电机的反馈。
2. **验证标定和静止平衡。** 在保护架上运行正常固件，等待灯板显示绿色呼吸，表示已进入 `READY`。保持防跌落保护，选择手柄或 ROS 2 请求起立，先验证静止平衡，再测试运动。
3. **结束测试。** 主动请求软停，支撑机身并确认电机已卸力。停止发包、拔掉 USB 或手柄掉线后，底盘仍可能保持平衡。遇到危险时直接切断动力。

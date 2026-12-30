# Two-Wheeled Legged Robot Based on the Arduino Ventuno Q

Four hip motors adjust the angle and length of each leg, and two wheel motors drive the robot. The chassis controller uses feedback from a six-axis IMU and all six motors to calculate the torque needed to maintain balance at 250 Hz. The robot can calibrate automatically, stand up, balance, drive, and perform a soft stop. It accepts motion commands from an Xbox controller or ROS 2.

| Front view and expression display | Side view and leg linkage |
|:---:|:---:|
| ![Front view of the robot with the display above the legs](Pic/IMG20261229001017.jpg) | ![Side view showing the hip joints, linkage, and wheel](Pic/IMG20261229001030.jpg) |

[Watch the robot in action](Pic/运行演示.mp4) · [View robot and assembly photos](Pic/) · [Main components list](主要器件清单.xlsx)

## How the system works

The Ventuno Q's STM32H5F5 microcontroller (MCU) handles real-time balance and motor control. Its application processor (MPU) runs Linux and handles ROS 2 navigation, perception, and user interaction. A separate ESP32-C3 connects the Xbox controller directly to the chassis, so you can test remote control independently of ROS 2.

```text
Xbox controller ── BLE ──▶ ESP32-C3 ── UART ──▶ STM32H5F5 ◀── USB CDC ──▶ Linux MPU
                                                   ▲  ↕                   ROS 2
                                                 IMU  Six motors          Navigation and perception
```

- **Xbox control.** The ESP32-C3 packs stick, trigger, and button states into an 11-byte serial frame and sends one frame about every 10 ms. The chassis firmware handles requests to stand up, drive, perform a soft stop, or trigger an emergency stop.
- **Navigation and perception.** The ROS 2 `stm32_bridge` package sends motion commands to the chassis and receives telemetry such as attitude, velocity, and leg status. The host workspace also includes LiDAR mapping, Nav2 navigation, multi-waypoint patrols, person following, and a web dashboard.
- **Voice and display.** The voice assistant supports wake-word detection, speech recognition, conversations with a cloud-based language model, and spoken responses. When display integration is enabled, the assistant sends expression changes and conversation text to the Qt display through the `/tmp/gif_cmd` named pipe.

## Project structure

```text
交付/
├── Code/                         Firmware, host applications, and flashing tools
│   ├── ESP32C3/                  Xbox Bluetooth controller receiver
│   ├── Flash2MCU/                MCU flashing tools, backup images, and serial test scripts
│   ├── VentunoQ-MCU/             STM32 chassis control project
│   └── VentunoQ-MPU/             ROS 2, Qt display, and voice assistant archives
├── Machine/                      Mechanical designs and fabrication files
│   ├── SolidWorks/               Main assembly, subassemblies, and parts
│   └── STEP/                     CNC machining, 3D printing, and sheet metal files
├── PCB/                          Circuit designs and PCB fabrication files
│   ├── VENTUNOQ MCU拓展板/       MCU expansion board
│   ├── 分电板/                   Power distribution board
│   └── 电子开关/                 Electronic switch
├── Pic/                          Robot photos and demonstration video
└── 主要器件清单.xlsx             Electronic components, cables, and hardware
```

## Hardware and fabrication

The robot uses six Unitree M8010 motors, two 6.5-inch solid tires, a Damiao BMI088 IMU module, and a 7-inch IPS touchscreen. The components list identifies the HIKROBOT stereo depth camera, HAOKAI microphone array, and LDROBOT LD-06 LiDAR as optional. Check the peripherals and cables needed for the perception, voice, or mapping features you plan to use.

| Task | Where to start |
|---|---|
| Inspect the mechanical assembly | Open [总装2.0.SLDASM](Machine/SolidWorks/总装2.0.SLDASM) in SolidWorks. Keep the referenced parts and subassemblies in the same directory. |
| Prepare for CNC machining | The [CNC parts](Machine/STEP/CNC/) include leg linkages, mounting plates, and supports. The [machining list](Machine/STEP/CNC/加工数量.txt) groups part quantities by material, including 6061 aluminum alloy and T300 carbon fiber. |
| Prepare for 3D printing | The [printable parts](Machine/STEP/3D/) include the quick-release battery plate, wheel hub supports, LED cover, and handle covers. The [print quantity list](Machine/STEP/3D/打印数量.txt) recommends PETG. |
| Prepare for sheet metal fabrication | See the [handle model](Machine/STEP/钣金/握把.STEP) and [fabrication quantities](Machine/STEP/钣金/加工数量.txt). |
| Fabricate PCBs and source components | The [MCU expansion board](PCB/VENTUNOQ%20MCU拓展板/), [power distribution board](PCB/分电板/), and [electronic switch](PCB/电子开关/) directories each contain project files, schematics, PCB drawings, a Gerber archive, and a board-specific bill of materials. |

## Software entry points

| Module | Project files and documentation |
|---|---|
| Chassis firmware | [Build and initial board bring-up](Code/VentunoQ-MCU/README_EN.md) · [Chassis control code](Code/VentunoQ-MCU/User/Control/) · [Configuration](Code/VentunoQ-MCU/User/Config/) · [Status LED patterns](Code/VentunoQ-MCU/WS2812_LED_EN.md) |
| Xbox receiver | [PlatformIO project guide](Code/ESP32C3/ESP32_connect_Xbox/README_EN.md) · [Serial frame format](Code/ESP32C3/ESP32_connect_Xbox/SERIAL_PROTOCOL_EN.md) |
| Flashing and recovery | [OpenOCD flashing tool](Code/Flash2MCU/flash_tui.py) · [MCU backup notes](Code/Flash2MCU/mcu-backup/README.md) · [Arduino App CLI manual](Code/Flash2MCU/arduino-app-cli-manual_EN.md) |
| Host and MCU integration | [USB CDC control and telemetry protocol](Code/VentunoQ-MCU/USB_CDC_ROS2_EN.md) · [Serial test script](Code/Flash2MCU/ros2_cdc.py) |

The [Linux host applications](Code/VentunoQ-MPU/) come in three archives. After extraction, use the entry points below. Each project's `README.md` lists its dependencies and startup options.

| Archive | Entry point after extraction |
|---|---|
| `ROS_Dev.tar.gz` | `ROS_Dev/wheel_legged_-ros2/start.sh` |
| `QT_Dev.tar.gz` | `QT_Dev/emotion_display/main.py` |
| `VoiceAssistant.tar` | `VoiceAssistant/main.py`. Use `VoiceAssistant/service.sh` to manage the service. |

For a guide to the source directories and ROS 2 packages, see the code directory index in [Chinese](Code/PROJECT_STRUCTURE_CN.md) or [English](Code/PROJECT_STRUCTURE_EN.md).

## Initial board bring-up and integration testing

> **Secure the body with both legs and wheels off the ground. Keep the mechanism's full range of motion clear and have an independent motor power cutoff switch ready.** The `Debug` and `Release` firmware builds start calibration automatically after power-up or reset. The hip joints will move during calibration.

1. **Check wiring and feedback.** Follow the [chassis firmware guide](Code/VentunoQ-MCU/README_EN.md) to verify motor IDs, interfaces, and mounting directions. Start with the `ImuPolled` preset to check feedback from the IMU and all six motors while sending zero-torque commands.
2. **Verify calibration and stationary balance.** Run the normal firmware with the robot secured on a safety stand. Wait for the LEDs to pulse green, indicating `READY`. Keep fall protection in place and use the Xbox controller or ROS 2 to request standing. Verify stationary balance before testing motion.
3. **End the test.** Request a soft stop, support the body, and verify that the motors are no longer applying torque. The chassis may continue balancing if you stop sending commands, unplug USB, or lose the controller connection. In an emergency, cut motor power immediately.

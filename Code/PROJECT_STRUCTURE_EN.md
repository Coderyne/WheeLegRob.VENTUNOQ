# VentunoQ Project Directory Structure

[简体中文](PROJECT_STRUCTURE_CH.md)

`Code/` contains four delivery directories for the Xbox receiver firmware, MCU flashing tools and backups, wheeled-leg chassis firmware, and applications that run on the VentunoQ Linux MPU. Paths are relative to `Code/` unless they refer to the contents of an archive.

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

## ESP32C3 — Xbox controller receiver

The project is in [ESP32C3/ESP32_connect_Xbox/](ESP32C3/ESP32_connect_Xbox/). The ESP32-C3 receives Xbox controller input over BLE, sends stick, trigger, and button data to the chassis MCU over UART, and accepts vibration triggers.

| File or directory | Contents |
|---|---|
| [platformio.ini](ESP32C3/ESP32_connect_Xbox/platformio.ini) | PlatformIO board, framework, and dependency settings |
| [src/main.cpp](ESP32C3/ESP32_connect_Xbox/src/main.cpp) | Firmware entry point for the BLE connection and serial I/O |
| [src/](ESP32C3/ESP32_connect_Xbox/src/) | Controller notification parser, BLE driver, and HID vibration reports |
| `include/`, `lib/`, `test/` | PlatformIO directories for headers, libraries, and tests |

See the [ESP32-C3 README](ESP32C3/ESP32_connect_Xbox/README_EN.md) for board configuration, building, and uploading. The [Xbox serial protocol](ESP32C3/ESP32_connect_Xbox/SERIAL_PROTOCOL_EN.md) covers the 11-byte frame, checksum, and disconnect behavior.

## Flash2MCU — MCU flashing and backups

| File or directory | Contents |
|---|---|
| [flash_tui.py](Flash2MCU/flash_tui.py) | Terminal-based OpenOCD flashing tool for BIN, ELF, and HEX firmware |
| [ros2_cdc.py](Flash2MCU/ros2_cdc.py) | Chassis USB CDC telemetry reader, command test tool, and offline self-test |
| `Flash2MCU/mcu_flash_full.bin` | Full 4 MiB MCU flash backup with the same SHA-256 as the file of the same name in `mcu-backup/` |
| [mcu-backup/](Flash2MCU/mcu-backup/) | Full flash backup, separate bootloader and application-region backups, and [backup notes](Flash2MCU/mcu-backup/README.md) |
| [arduino-app-cli user manual](Flash2MCU/arduino-app-cli-manual_EN.md) | Arduino App Lab application lifecycle, logs, and system management commands |

Build the custom chassis firmware from `VentunoQ-MCU/`. Flashing tools and recovery images are in `Flash2MCU/`. See the CLI manual in this directory for the Arduino App Lab workflow.

## VentunoQ-MCU — STM32 chassis firmware

The chassis firmware runs on the STM32H5F5 and uses ThreadX to schedule IMU acquisition, motor communication, and balance control. It receives Xbox input from the ESP32-C3 over UART and exchanges commands and telemetry with the ROS 2 bridge on the Linux MPU over USB CDC.

| File or directory | Contents |
|---|---|
| [User/](VentunoQ-MCU/User/) | Application tasks (`App/`), chassis state machine and balance control (`Control/`), settings (`Config/`), device and board drivers (`Devices/`, `BSP/`), and communication protocols (`Protocol/`) |
| [Core/](VentunoQ-MCU/Core/) | MCU entry point, peripheral initialization, interrupts, and ThreadX startup |
| `AZURE_RTOS/`, `USBX/`, `Drivers/`, `Middlewares/` | RTOS initialization, USB CDC device, STM32 drivers, and middleware |
| [Tests/](VentunoQ-MCU/Tests/) | Host regression tests, simulated peripherals, USB CDC test script, and UART5 loopback tests |
| `VentunoQ.ioc`, `CMakeLists.txt`, `CMakePresets.json`, `cmake/` | STM32CubeMX configuration, CMake build entry point, presets, and cross-compilation toolchain |

See the [chassis firmware README](VentunoQ-MCU/README_EN.md) for building and initial board bring-up. The [USB CDC ROS2 protocol](VentunoQ-MCU/USB_CDC_ROS2_EN.md) documents communication, and the [WS2812 LED table](VentunoQ-MCU/WS2812_LED_EN.md) lists status indications.

## VentunoQ-MPU — Linux host applications

This directory contains three archives. The paths below are relative to the extracted contents of each archive.

| Archive | Extracted directory | Entry points and purpose |
|---|---|---|
| [ROS_Dev.tar.gz](VentunoQ-MPU/ROS_Dev.tar.gz) | `ROS_Dev/wheel_legged_-ros2/` | ROS 2 Jazzy workspace. Start with `start.sh` and see `README.md` for usage. |
| [QT_Dev.tar.gz](VentunoQ-MPU/QT_Dev.tar.gz) | `QT_Dev/emotion_display/` | PySide6 full-screen expression display. `main.py` is the entry point, `gif_source/` contains the GIFs, and `fifo_handler.py` handles named-pipe commands. |
| [VoiceAssistant.tar](VentunoQ-MPU/VoiceAssistant.tar) | `VoiceAssistant/` | Voice assistant with wake-word detection, speech recognition, cloud model conversations, and spoken responses. The entry point is `main.py`. See `service.sh` for service management and `config.example.json` for sample configuration. |

The ROS 2 workspace's `src/` contains `stm32_bridge` (chassis USB CDC), `wheel_foot_nav` (mapping and navigation), `perception`, `mqtt_bridge`, `region_manager`, `patrol_manager`, and `system_monitor`. The workspace also contains `ldlidar_ros2_ws/` for LiDAR and `web/` for the web dashboard.

In the voice assistant archive, `voice_assistant/`, `models/`, and `web/` contain the application modules, speech models, and web console. When display integration is enabled, the voice assistant sends expressions and text to the display through the `/tmp/gif_cmd` named pipe.

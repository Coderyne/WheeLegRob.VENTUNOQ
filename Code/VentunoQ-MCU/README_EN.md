# VentunoQ Wheeled-Leg Robot Chassis Firmware

VentunoQ runs ThreadX on the STM32H5F5 and uses feedback from a six-axis IMU and six Unitree motors to balance the wheeled-leg chassis at 250 Hz. The chassis supports automatic calibration, standing, driving, and soft stops. It can be controlled with an Xbox controller or a ROS2 bridge node on a host computer.

> **Use `ImuPolled` the first time you run the firmware on the board.** `Debug` and `Release` calibrate automatically after power-up or reset. The hip motors move without a command from the controller or host. Before flashing, secure the body with the legs and wheels suspended, clear the mechanism's range of motion, and have an independent motor power cutoff switch ready.
>
> **Stopping command transmission, unplugging USB, or losing the controller connection does not guarantee torque removal.** The chassis may continue balancing while standing. To end a test normally, request a soft stop and verify that motor torque has been removed. If a hazardous situation develops, cut motor power directly.

## Building the firmware

Run the commands in the repository root containing `VentunoQ.ioc` and `CMakePresets.json`. You need CMake 3.22 or later, Ninja, and the Arm GNU toolchain. Make sure `arm-none-eabi-gcc` is available in your terminal.

```powershell
cmake --preset ImuPolled
cmake --build --preset ImuPolled
```

Output goes to `build/ImuPolled/`, including `VentunoQ.elf` for debugging and `VentunoQ.hex` and `VentunoQ.bin` for flashing. When switching firmware, change the preset name in both commands and verify the directory containing the file you will flash.

| Preset | Purpose | Motor behavior or wiring requirements |
| --- | --- | --- |
| `ImuPolled` | Initial communication check for the IMU and all six motors | Polls at 50 Hz, sends only zero torque, and ignores stand requests |
| `ImuProbe` | Step-by-step troubleshooting of IMU communication | Probes the IMU with chassis closed-loop control disabled |
| `UART5Loopback` | Checks UART5 transmit and receive | Isolate the external driver before wiring the loopback |
| `Debug` / `Release` | Normal chassis control with Xbox and ROS2 support | Calibrates automatically and accepts stand requests once the conditions are met |

## Initial board bring-up

1. **Turn off power and check the wiring.** Verify serial ports, motor IDs, and common ground against the table below. Check the [mechanical parameters and mounting directions](User/Config/robot_config.h) and make sure all four hip joints have clearance from their mechanical stops.
2. **Verify feedback with `ImuPolled`.** Watch `imu_stats`, `motor_stats`, and `motor_echo`. Check each motor's feedback ID, encoder direction, temperature, error bits, and timeout bits. If the IMU fails to respond, follow the [IMU troubleshooting guide](IMU联调.md) step by step.
3. **Verify automatic calibration on a safety stand.** Confirm that the motors' built-in communication timeout protection works, then flash the normal firmware. After reset, keep everyone clear of the mechanism's range of motion and wait for calibration to finish. With the default LED configuration, pulsing green indicates `READY`. The robot is still waiting to stand.
4. **Test stationary balance before testing motion.** Keep fall protection in place and choose one of the control methods below. Watch `motor_round_us`, `motor_max_us`, and `motor_missed` to check polling duration and missed cycles. If the robot fails to stand, follow the [chassis troubleshooting guide](底盘联调.md) to check attitude, feedback, and safety conditions.

### Hardware interfaces

| Device | Interface | Configuration |
| --- | --- | --- |
| Damiao DM-IMU-L1 | USART3 | 1 Mbps, device ID 1 |
| Unitree motors | UART5, RS485 with automatic direction control | 4 Mbps. Left front hip, left rear hip, and left wheel use IDs 1–3. The right side uses IDs 4–6 in the same order. |
| Xbox receiver | USART6 | 115200 baud, PE12 receive |
| ROS2 bridge node | USB CDC | The normal firmware exchanges binary frames. Diagnostic presets emit text heartbeats. |
| VOFA+ | UART7 | 230400 baud, JustFloat, disabled by default |
| WS2812 LED board | PE14, TIM1_CH4 | Connect to the LED board's DIN input. Eight LEDs, enabled by default. |

## Control and stopping

### Xbox controller

After the chassis has been in `READY` for at least 500 ms, release the buttons, center the sticks, and press the Xbox button in the center to request standing. While the Xbox controller is in control, press the center button again to request a soft stop. If a stand request is rejected, address the cause and release and press the button again. Holding it down does not retry the request.

Press **LB + RB + A** together to request a latched emergency stop. The combination also works during ROS2 control. If calibration has finished, release all three buttons and then press them together again to clear the latch and return to `READY`. An emergency stop before or during calibration requires a reset, which restarts calibration.

### ROS2 host

The ROS2 node runs on the host computer and exchanges binary frames with the MCU over USB CDC. Before connecting, read the [frame format, field units, and examples](USB_CDC_ROS2_EN.md).

- For **read-only monitoring**, receive telemetry only. The target rate is 50 Hz. An all-zero command requests a soft stop, even during Xbox control.
- **Standing or taking control** requires one valid `ENABLE` frame. A zero-speed frame is sufficient. For continuous motion, send commands at 20–50 Hz.
- **At the end of a test**, send `STOP`. If commands time out while the robot is standing, the chassis sets target speed to zero and keeps balancing. The body may descend during a soft stop. A soft stop requested early in the stand-up sequence may remove torque immediately, so keep the body supported.

## Project layout

The tree below shows the main source files, project configuration, and troubleshooting documentation relative to the Git repository root. Start in [User/](User/) for day-to-day development. Consult [Core/](Core/) when troubleshooting startup initialization or interrupts.

```text
VentunoQ/
├── User/                         # Robot application code
│   ├── App/                      # ThreadX tasks, chassis scheduling, IMU acquisition, and status indicators
│   ├── Control/                  # Chassis state machine, balance algorithm, controller logic, and control handoff
│   ├── Config/                   # Mechanical parameters, LQR gains, safety thresholds, and feature switches
│   ├── Devices/                  # Device frame decoding and command encoding
│   │   ├── DM_IMU/               # Damiao inertial measurement unit
│   │   ├── Unitree/              # Unitree motors
│   │   └── Xbox/                 # Controller receiver
│   ├── BSP/                      # Board drivers, serial interrupts, RS485 motor bus, and LED board
│   ├── Protocol/                 # ROS2 binary frame and VOFA+ JustFloat encoding and decoding
│   └── README.md                 # Task entry points, debug variables, and status LEDs
├── Core/
│   ├── Inc/                      # Board pin definitions and HAL and ThreadX configuration headers
│   └── Src/                      # main entry point, peripheral initialization, interrupts, and ThreadX startup
├── AZURE_RTOS/App/               # Azure RTOS initialization and memory configuration
├── USBX/                         # USB device descriptors, CDC application, and target configuration
├── Drivers/                      # CMSIS and STM32H5 HAL drivers
├── Middlewares/ST/               # ThreadX and USBX middleware sources
├── Tests/                        # Host test cases and run_control_tests.ps1
│   └── fakes/                    # Simulated peripherals and system interfaces for host tests
├── cmake/                        # Cross-compilation toolchain and CubeMX build configuration
├── CMakeLists.txt                # Firmware targets, source lists, and build options
├── CMakePresets.json             # Build presets and output directories
├── VentunoQ.ioc                  # STM32CubeMX project configuration
├── startup_stm32h5f5xx.s         # Startup code and interrupt vector table
├── STM32H5F5xx_FLASH.ld          # Flash linker script
├── STM32H5F5xx_RAM.ld            # RAM linker script
├── IMU联调.md                    # IMU probing and communication troubleshooting
├── 底盘联调.md                   # Motor calibration, stand-up testing, and fault diagnosis
├── USB_CDC_ROS2.md               # Host command and telemetry protocol
├── USB_CDC_调试记录.md           # USB CDC debugging and troubleshooting notes
└── build/                        # Locally built firmware and test programs, ignored by Git
```

## Code navigation

[ThreadX initialization](Core/Src/app_threadx.c) starts the application tasks. In normal mode, the [IMU task](User/App/app_imu.c) and [chassis task](User/App/app_chassis.c) each run at 250 Hz, offset by half a cycle. Each chassis cycle reads the IMU snapshot and the previous cycle's motor feedback, processes control requests, calculates torque, and polls the motors in the order `1 → 4 → 2 → 5 → 3 → 6`. It stores the feedback for the next cycle.

| Topic | Entry points |
| --- | --- |
| Calibration, standing, soft stop, and fault state machine | [chassis.c](User/Control/chassis.c) · [Safety thresholds](User/Config/safety_config.h) |
| Balance control, leg kinematics, and torque calculation | [balance.c](User/Control/balance.c) · [LQR gains](User/Config/balance_gains.h) · [Control parameters](User/Config/control_config.h) |
| Controller buttons, ROS2 takeover, and timeouts | [xbox.c](User/Control/xbox.c) · [control_source.c](User/Control/control_source.c) |
| Motor bus and serial callbacks | [motor_bus.c](User/BSP/motor_bus.c) · [uart_callbacks.c](User/BSP/uart_callbacks.c) |
| USB CDC communication | [Protocol codec](User/Protocol/ros2_protocol.c) · [USB debugging notes](USB_CDC_调试记录.md) |
| Status LEDs and debug output | [LED configuration](User/Config/led_config.h) · [Communication configuration](User/Config/communication_config.h) · [LED patterns and diagnostic channels](User/README.md) |

To enable VOFA+, set `ENABLE_VOFA` to `1` in `User/Config/communication_config.h`, then rebuild and flash the firmware. When changing the control frequency, review any safety windows measured in frames or cycles.

## Host tests

Run the tests in PowerShell with a local GCC installation (`gcc`). No hardware connection is required.

```powershell
./Tests/run_control_tests.ps1
```

The default tests cover the IMU and motor protocols, serial fault recovery, control handoff, the chassis state machine, VOFA+, and WS2812. If the old project is available locally at `../old/STM32H723.WheeLeg.Unitree/`, you can also run legacy ROS2 codec comparisons and 40 comparison cases for geometry, LQR, and Jacobian matrices.

```powershell
./Tests/run_control_tests.ps1 -Legacy
```

The host tests use simulated peripherals. Verify actual interrupt latency, RS485 timing, motor directions, and whole-robot balance on hardware.

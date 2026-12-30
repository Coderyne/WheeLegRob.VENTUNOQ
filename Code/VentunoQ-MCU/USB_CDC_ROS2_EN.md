# VentunoQ ROS2 Control Protocol (USB CDC)

VOFA+ is disabled by default in all presets. For UART7 debugging or fallback diagnostic output during a fault, set `ENABLE_VOFA` to `1` in `User/Config/communication_config.h`, then rebuild and flash the firmware. The UART debug data described below assumes VOFA+ is enabled.

This document applies to the **Debug and Release** firmware. A ROS2 bridge node on the host exchanges binary frames over the USB CDC virtual serial port. ROS2 runs on the host. The bridge node defines topic names, message types, and QoS. The ImuPolled, ImuProbe, and UART5Loopback diagnostic presets use CDC text heartbeats and do not support this protocol.

| Direction | Header, type, and payload length (hex) | Payload format (Python struct) | Frame size | Timing |
|---|---|---|---:|---|
| Host → chassis, control command | `AA 55 02 19` | `<6fB` | 31 bytes | One frame is sufficient to stand. For continuous motion, use 20–50 Hz. |
| Chassis → host, status telemetry | `AA 55 01 60` | `<23f4B` | 102 bytes | Target 50 Hz, one frame every 20 ms |

**Stand with one frame.** Once the chassis meets the conditions for standing, send one command with `flags = 0x01` and zero for speed and all other motion targets. After standing successfully, the robot stays upright without a heartbeat. **Stopping transmission, closing the serial port, or unplugging USB does not remove motor torque.** At the end of a test, send STOP and verify that the body is supported and motor torque has been removed.

**Send no commands during read-only monitoring.** `0x00` requests a soft stop, even during Xbox control. A zero-speed `ENABLE` still requests standing or takes over control. The chassis calibrates automatically after power-up or reset. Before testing, secure the body, clear the mechanism's range of motion, and prepare an independent power cutoff switch.

## 1. Common frame format

Offsets start at **byte 0 of the complete frame**. All ranges are inclusive. Multibyte values use little-endian byte order, and floating-point values use IEEE 754 binary32. Pack the fields as shown, with no alignment padding, line endings, or frame trailer.

| Byte offset | Type | Field | Description |
|---|---|---|---|
| 0–1 | 2 bytes | header | Fixed at `AA 55` |
| 2 | uint8 | type | `0x02` for control, `0x01` for telemetry |
| 3 | uint8 | length | Payload size N in bytes, 25 for control and 96 for telemetry |
| 4–N+3 | N bytes | payload | See the field tables below |
| N+4–N+5 | uint16 | crc | Low byte first, high byte second |

**CRC16-CCITT** uses polynomial `0x1021` and initial value `0xFFFF`, with no input or output reflection and no final XOR. It covers the type, length, and payload, or `frame[2:-2]` in Python. This is bytes 2–28 for control frames and bytes 2–99 for telemetry frames.

CDC is a byte stream. The receiver should buffer incomplete frames, search for the header, check the type and length, and validate the CRC once the full frame is available. If validation fails, resume the search at the byte after the candidate header's first byte. A read can return part of a frame or several frames. If the firmware has an incomplete frame buffered and the next nonempty read arrives more than 500 ms after the previous one, it discards the partial frame. It also resynchronizes after reconnection.

The protocol has no ACK or command sequence number. Receiving telemetry confirms traffic from the chassis to the host. Execution of an individual command cannot be inferred from telemetry reception alone.

## 2. Control command (31 bytes)

### 2.1 Fields and units

| Byte offset | Field | Type | Unit | Firmware behavior |
|---|---|---|---|---|
| 4–7 | timestamp | float32 | s | Host timestamp. Timeouts use the MCU's receive time. |
| 8–11 | speed | float32 | m/s | Signed linear speed target, limited according to the current target leg length |
| 12–15 | yaw_rate | float32 | rad/s | Yaw rate, limited to ±2.5. Positive values increase the target heading. |
| 16–19 | roll | float32 | rad | Roll target, limited to ±0.4 |
| 20–23 | height | float32 | m | Target leg length. Accepts 0.15–0.32. Values outside this range retain the previous target. Use 0 to leave leg length unchanged. |
| 24–27 | pitch | float32 | rad | Reserved. Set to 0. Currently unused by the controller. |
| 28 | flags | uint8 | — | Control flags, see below |
| 29–30 | crc | uint16 | — | Little-endian CRC16 |

All six floats in a motion-enable frame must be finite, including the timestamp and the reserved field. Stop, emergency-stop, and non-enabled frames ignore the floating-point targets, but still require valid frame length and CRC. C/C++ senders should explicitly write the 25-byte payload. Sending `sizeof(RosCommand)` bytes directly may include trailing padding.

### 2.2 Flags

| Value | Name | Behavior |
|---|---|---|
| `0x00` | DISABLE | Requests a soft stop while standing. After returning to READY, send this value separately to clear the ROS2 re-enable lockout. |
| `0x01` | ENABLE, bit 0 | Requests standing in READY. While standing, takes control or updates targets. |
| `0x02` | STOP, bit 1 | Requests a soft stop, with special handling during the first 500 ms after stand-up begins. |
| `0x04` | ESTOP, bit 2 | Removes torque and latches the emergency stop. Clear the cause and reset the system. |

Priority is **ESTOP > STOP > ENABLE**. The upper five bits are reserved and should be zero. Use one value from the table per frame. Before the chassis consumes a batch of input, the latest valid frame supplies the motion targets, while stop and emergency-stop events are retained. Sending STOP and ENABLE back-to-back cannot reliably re-enable the chassis.

### 2.3 Target updates

- The first frame sent from READY requests standing and initializes leg length from the current measurement. If this frame carries a nonzero speed or yaw rate, subsequent control cycles keep applying those targets until they are updated or time out. Use zero speed and zero yaw rate to stand in place.
- Each time the chassis consumes a new command, the roll target moves 50% of the way toward the clamped command, and the leg length target moves 30% of the way toward a valid command. `roll = 0` levels the body. `height = 0` retains the existing leg length target.
- The 250 Hz chassis thread integrates target position and heading using the actual elapsed time. It uses the most recent targets between frames until they time out. When taking control, start with zero speed and yaw rate, then increase the motion targets gradually.
- To **stop moving and remain standing**, send `ENABLE` with `speed = 0` and `yaw_rate = 0`. If you simply stop sending, the chassis keeps applying the last frame until more than 500 ms elapses. Setting linear speed to zero alone still allows turning.
- ROS2 and Xbox share linear speed limiting and position integration. At zero speed, integration stops and the accumulated target position is retained. The chassis continues to correct any deviation from that position. ROS2 accepts m/s directly, bypassing the controller stick dead zone and ±1 m/s input range.
- Let h be the current target leg length in meters. The linear speed limit is ±vmax in m/s. For h ≤ 0.23, `vmax = 2 - (h - 0.14) × 0.5 / 0.09`. For h > 0.23, `vmax = 1.5 - (h - 0.23) × 10`. The limit is 1.5 m/s at 0.23 m and 0.6 m/s at 0.32 m.

## 3. Status telemetry (102 bytes)

The table uses the firmware field names. Left-leg data comes first, followed by right-leg data. Where two offsets are listed, they refer to the same field for the left and right legs, respectively.

| Byte offset | Field | Type | Unit and meaning |
|---|---|---|---|
| 4–7 | timestamp | float32 | MCU uptime in seconds, restarted on reset |
| 8–11 | roll | float32 | Roll angle, rad |
| 12–15 | pitch | float32 | Pitch angle, rad |
| 16–19 | yaw | float32 | Yaw angle, rad, wrapped to approximately −π to π |
| 20–31 | gyro[3] | float32 × 3 | Body-frame X, Y, and Z angular velocities, rad/s |
| 32–43 | accel[3] | float32 × 3 | World-frame X, Y, and Z motion accelerations, with gravity removed, m/s² |
| 44–47 | velocity | float32 | Estimated linear velocity, m/s |
| 48–51 | position | float32 | Controller-estimated displacement, m. May reset to zero when the controller resets. |
| 52–55 / 72–75 | leg[L/R].theta | float32 | Virtual leg swing angle, rad |
| 56–59 / 76–79 | leg[L/R].length | float32 | Virtual leg length, m |
| 60–63 / 80–83 | leg[L/R].wheel | float32 | Clamped wheel torque command, N·m |
| 64–67 / 84–87 | leg[L/R].moment | float32 | Virtual hip torque, N·m |
| 68–71 / 88–91 | leg[L/R].dtheta | float32 | Virtual leg swing angular velocity, rad/s |
| 92–95 | battery | float32 | Battery voltage, V. Currently fixed at 0. |
| 96 | running | uint8 | 1 while standing or performing a soft stop, 0 otherwise |
| 97 | jump | uint8 | Jump flag. Currently fixed at 0. |
| 98 | lifted[0] | uint8 | 1 when the left leg is off the ground |
| 99 | lifted[1] | uint8 | 1 when the right leg is off the ground |
| 100–101 | crc | uint16 | Little-endian CRC16 |

**Keep these distinctions in mind when parsing telemetry.**

- The existing Python tool calls `running` `start_flag` and `lifted` `contact_L/R`. Despite the field name, **1 means off the ground**. The firmware also fills in 0 when no valid solution is available, so 0 alone does not establish ground contact.
- In READY, the firmware can return leg and odometry data when a valid preliminary solution is available. Both torque fields are zero outside closed-loop control. Without closed-loop control or a valid preliminary solution, leg and odometry fields are zero. When the IMU goes offline, the attitude may retain its last value. Check UART7 CH3 for validity.
- `running = 1` can also indicate Xbox control or a soft stop in progress. USB telemetry omits the control source, READY flag, and specific fault codes. Use VOFA+ CH12 and CH22 during testing to distinguish chassis state and control ownership.

## 4. Startup, control ownership, and stopping

### First startup

1. Secure the body with the legs and wheels suspended, and stop any process that automatically sends ENABLE. Calibration starts no earlier than 10 seconds after chassis initialization and normally finishes at about 13 seconds. If the stationary conditions are unmet, calibration is delayed. If it has not started by 20 seconds, a startup timeout latches.
2. Start by reading telemetry only. Verify that CH12 has been 3 (READY) for at least 500 ms, feedback from all six motors is healthy, the IMU is valid, and joint and geometry checks pass. During stand-up, motor speed and virtual leg tilt limits are suspended. Virtual leg tilt protection resumes after the 500 ms ramp-up. Stand-up requires an absolute pitch of ≤ 30° and an absolute roll of < 0.26 rad.
3. With fall protection in place, send one zero-speed ENABLE and check whether CH12 changes to 4 (STANDING). If the conditions are unmet, the frame is not retried automatically. ROS2 can request standing independently of Xbox. Stand requests are not queued during calibration, a fault, or a soft stop. Repeated ENABLE frames continue to request standing on later cycles.

### Control handoff

| Scenario | Chassis behavior |
|---|---|
| USB is read-only and Xbox is online | Xbox can control the chassis independently. |
| Xbox has control and no valid controller frame arrives for 100 ms | Zeros the controller's target speed, stops accumulating target position and heading, and maintains balance. A controller disconnect does not trigger an emergency stop during stand-up ramp-up. |
| A valid ENABLE permitted to take over arrives during Xbox control | ROS2 takes control in the current cycle, even if the Xbox controller has already gone offline. |
| ROS2 is sending valid control commands | Ignores ordinary controller motion and disconnects. The LB + RB + A emergency stop remains active. Reconnecting the controller does not reclaim control. |
| CDC deactivates or the gap between valid commands exceeds 500 ms during ROS2 control | Zeros target linear speed, stops integrating position and heading, and retains the last target position, heading, leg length, and roll. Releases control and maintains balance. CH12 stays at 4 and CH22 changes to 0. |

While the chassis remains standing, a new valid ENABLE can take control directly. Xbox must first send an online frame with all buttons released and sticks centered before controller input is accepted. ROS2 takes priority if both sources request control at the same time. After a normal disconnect, CH21 changes to 0. CH27 counts individual timeout events and does not increment on every cycle. A CDC disconnect alone may leave CH27 unchanged.

### Stopping and recovery

| Trigger | Behavior and recovery |
|---|---|
| STOP or DISABLE while standing normally | Retracts the legs to a target of 0.147 m and removes torque after 300 ms of stability, with a maximum duration of 5 seconds. `running` remains 1 during the soft stop. |
| Soft stop requested within the first 500 ms after stand-up begins | Removes torque immediately and sets CH12 to 100. If the chassis is calibrated and motor feedback, stationary, joint range, attitude, and cycle checks all pass continuously for 1 second, it automatically returns to READY with zero torque. |
| USB ESTOP | Triggers an emergency stop and sets CH12 to 100, latched until reset. Ordinary ENABLE and DISABLE cannot clear it. |
| Xbox emergency-stop button combination | Sets CH12 to 1300. Once calibrated, release all three buttons and press them together again to return to READY. An emergency stop before or during calibration requires a reset. |

**Re-enable after recovering from a fault to READY.** Stop the old ENABLE send loop and verify that the chassis has returned to READY. Send a standalone `0x00` frame, ensure the chassis has processed it, and then send a new ENABLE. Allow at least one chassis cycle (4 ms) between the frames. Sending them separately with one 50 Hz send interval (20 ms) between them is recommended. USB has no ACK. Use CH23 and CH24 to help verify processing. Wait until READY has held for 500 ms before requesting standing.

## 5. Host implementation and test vectors

### Offline verification

The example only constructs byte strings and does not open a serial port. The sample control frame enables motion. **Do not send it directly to an unsecured robot.**

```python
import binascii
import struct

def frame(kind, payload):
    body = bytes([kind, len(payload)]) + payload
    crc = binascii.crc_hqx(body, 0xFFFF)
    return b"\xaa\x55" + body + struct.pack("<H", crc)

cmd = frame(2, struct.pack("<6fB", 1.0, 0.5, -0.25, 0.125, 0.25, 0.0, 0x01))
assert len(cmd) == 31 and cmd[-2:] == bytes.fromhex("A3 9F")
print(cmd.hex(" "))

# Synthetic telemetry vector with the values 1 through 23 followed by four flag bytes.
tlm = frame(1, struct.pack("<23f4B", *range(1, 24), 1, 0, 1, 0))
assert len(tlm) == 102 and tlm[-2:] == bytes.fromhex("6B 2E")
```

Expected control frame (CRC value `0x9FA3`):

```text
AA 55 02 19 00 00 80 3F 00 00 00 3F 00 00 80 BE
00 00 00 3E 00 00 80 3E 00 00 00 00 01 A3 9F
```

### Repository tool

Run the following from the VentunoQ root directory. The offline self-test requires only the Python standard library. Serial access requires pyserial. The reference tool opens the virtual serial port at 115200 baud. The Windows example uses COM7. On Linux, use a port such as `/dev/ttyACM0`. Allow only one process to open the CDC port at a time.

```powershell
python Tests/ros2_cdc.py --self-test
python -m serial.tools.list_ports
python Tests/ros2_cdc.py COM7
```

By default, the tool is read-only. Press Ctrl+C to exit and display the frame count, error count, and average frame rate. The bridge should keep reading telemetry so the firmware's USB transmit thread does not block when the host falls behind. The firmware's receive and chassis threads run independently.

| Additional option | Purpose |
|---|---|
| `--disable` | Sends one `0x00` frame. Use it to verify the host-to-chassis link while stationary in READY. |
| `--stop` | Sends one `0x02` frame to request a soft stop. |
| `--estop` | Sends one `0x04` frame to latch an emergency stop. |
| `--start-once` | **Drives the motors.** Sends one zero-speed ENABLE and exits without sending STOP. Do not combine it with motion parameters. |
| `--enable 3` | **Drives the motors.** Sends ENABLE at 50 Hz for 3 seconds and attempts to send STOP on normal exit or Ctrl+C. |

Example of standing with one frame. Replace the device port and verify that the stand-up conditions are met and fall protection is in place.

```powershell
python Tests/ros2_cdc.py COM7 --start-once
```

The tool confirms only that the serial write succeeded. Check the chassis to verify that it stood. If no other control source takes over, after more than 500 ms you should see CH12 = 4, CH21 = 0, and CH22 = 0. Once normally standing, run `python Tests/ros2_cdc.py COM7 --stop` separately to retract the legs. If the serial port is unavailable, use independent safety measures.

In `--enable` motion mode, you can specify `--speed`, `--yaw-rate`, `--roll`, and `--height`. All default to 0. The tool limits absolute speed to 2 m/s, and the firmware applies its own limit based on leg length. To parse live serial data, reuse [Decoder.feed](Tests/ros2_cdc.py). Pass byte chunks of any length and iterate over the returned telemetry dictionaries.

## 6. Troubleshooting with VOFA+

The dedicated UART7 debug port uses **230400 baud, 8N1, JustFloat, and 20 Hz**. These diagnostic channels are available on UART7 only.

| Channel | Meaning |
|---|---|
| CH3 | IMU validity flag, 1 means valid |
| CH12 | Chassis state and fault code. 3 is READY, 4 is STANDING, and 5 is soft stop. See the [chassis troubleshooting guide](底盘联调.md). |
| CH13 | Xbox receiver serial link is online. The wireless link may still be down. |
| CH20 | CDC class is active. The host may still have the serial port closed. |
| CH21 | A valid command, including a stop command, arrived on the current connection within the last 500 ms |
| CH22 | Control source. 0 means none, including when the chassis remains standing after a command stream stops. 1 means Xbox and 2 means ROS2. |
| CH23 | Flags from the most recent valid command. Earlier stop frames in the same batch may be absent. |
| CH24 | Cumulative count of valid commands |
| CH25 | Cumulative count of parsing errors, including invalid type, length, CRC, stale partial frames, or invalid motion fields |
| CH26 | Milliseconds since the last valid command, or −1 if none has arrived on the current connection |
| CH27 | Cumulative count of command timeouts during ROS2 control |

If read-only telemetry works but takeover fails, first check whether CH24 increases and CH25 keeps rising, then inspect CH12 and CH22. CH21 = 1 only indicates a recently received valid frame. In the debugger, inspect `ros_tx_ok`, `ros_tx_errors`, and `ros_rx_errors`. When CH12 = 100, use `chassis.start_aborted` to distinguish a recoverable stand-up abort from a latched emergency stop.

## 7. Implementation and regression tests

- [Frame definitions](User/Protocol/ros2_protocol.h) · [Codec and CRC](User/Protocol/ros2_protocol.c) · [USB I/O and sessions](User/App/app_ros2.c)
- [Control ownership and telemetry mapping](User/Control/control_source.c) · [Xbox input](User/Control/xbox.c) · [Chassis state machine](User/Control/chassis.c) · [Speed limits](User/Control/balance.h)
- [Communication timing](User/Config/communication_config.h) · [Safety thresholds](User/Config/safety_config.h) · [Control parameters](User/Config/control_config.h)
- `./Tests/run_control_tests.ps1` runs the [host regression tests](Tests/test_ros2.c). If the old H723 project is available, add `-Legacy` to compare encoding and decoding byte by byte.

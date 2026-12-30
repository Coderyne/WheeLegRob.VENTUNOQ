# Xbox Series X Controller Example for ESP32

This PlatformIO project demonstrates communication between an ESP32-C3 and an Xbox Series X controller over Bluetooth Low Energy (BLE).

## Project overview

The ESP32-C3 connects to an Xbox Series X or Xbox One controller, decodes button, stick, and trigger inputs, and sends them over a serial port. It also supports controller vibration feedback.

## Hardware requirements

- ESP32-C3 development board (defaults to [weactstudio_esp32c3coreboard](https://github.com/WeActStudio/WeActStudio.ESP32C3CoreBoard))
- Xbox Series X or Xbox One controller with Bluetooth support

## Software dependencies

- [PlatformIO](https://platformio.org/)
- Arduino framework
- [NimBLE-Arduino](https://github.com/h2zero/NimBLE-Arduino) (Bluetooth Low Energy stack)

## Project layout

```
├── platformio.ini                               # PlatformIO configuration
├── src/
│   ├── main.cpp                                 # Application entry point
│   ├── XboxControllerNotificationParser.h       # Controller notification parser
│   ├── XboxControllerNotificationParser.cpp     # Parser implementation
│   ├── XboxSeriesXControllerESP32_asukiaaa.hpp   # Controller BLE driver
│   └── XboxSeriesXHIDReportBuilder_asukiaaa.hpp  # HID vibration report builder
└── README.md
```

## Features

- Decodes all Xbox Series X controller button inputs (Y/X/B/A/LB/RB/Select/Start/Xbox/Share/LS/RS/D-pad)
- Reads both analog sticks and normalizes their values to −100 to 100
- Reads both trigger positions and normalizes their values to 0 to 100
- Supports four vibration feedback modes (left, right, high frequency, and low frequency), with adjustable intensity, duration, and repetition count
- Sends custom 11-byte binary serial frames with a header and checksum over Serial1 (GPIO 20/21)
- Triggers 250 ms of vibration when Serial1 receives the `0x07 0x21` header, with a 300 ms cooldown to prevent repeated triggers
- Reconnects automatically after a Bluetooth disconnect. A disconnect or stale data (500 ms without a new notification) triggers recovery and neutral-input frames. The ESP32 restarts after more than two failed reconnection attempts or more than 5 seconds without new data.

## Usage

### 1. Set the controller MAC address

Edit line 7 of `src/main.cpp` and enter your controller's Bluetooth MAC address.

```cpp
XboxSeriesXControllerESP32_asukiaaa::Core
    xboxController("58:d0:05:0e:85:8d"); // Replace with your controller's address.
```

> **Find the controller's MAC address** through Windows Settings → Bluetooth & devices → Devices → Xbox Wireless Controller → Properties. You can also check the serial log after connecting.

### 2. Build and upload

```bash
# Build the project
pio run

# Upload to the ESP32-C3
pio run --target upload

# View serial output
pio device monitor
```

> PlatformIO installs the dependencies automatically based on `platformio.ini`.

If you use a different ESP32 board, update the `board` setting in `platformio.ini`.

### 3. Serial monitor

Once the ESP32 is connected, the serial log reports the controller connection status. After the controller connects, `Serial1` (GPIO 20/21, 115200 baud) continuously sends 11-byte binary frames.

## Serial protocol

Once connected, the ESP32 sends one 11-byte binary frame over Serial1 every 10 ms. See the [full serial protocol](SERIAL_PROTOCOL_EN.md) for encoding, vibration triggers, and disconnect behavior.

| Byte | Contents |
|------|------|
| 0–1 | Header `0x07 0x21` |
| 2 | Left stick X (−100 to 100 mapped to 28 to 228) |
| 3 | Left stick Y (−100 to 100 mapped to 28 to 228) |
| 4 | Right stick X (−100 to 100 mapped to 28 to 228) |
| 5 | Right stick Y (−100 to 100 mapped to 28 to 228) |
| 6 | Left trigger LT (0 to 100) |
| 7 | Right trigger RT (0 to 100) |
| 8 | Button group 1 (bit 0 = A, bit 1 = LB, bit 2 = RB, bit 3 = Xbox) |
| 9 | Button group 2 (bit 0 = B, bit 1 = X, bit 2 = Y) |
| 10 | Checksum (low 8 bits of the sum of the first 10 bytes) |

## Vibration control

The four vibration modes can be combined.

| Mode | Description |
|------|------|
| `left` | Upper-left motor |
| `right` | Upper-right motor |
| `center` | Both lower motors at high frequency and low intensity |
| `shake` | Both lower motors at low frequency and high intensity |

## Notes

1. Enter your controller's Bluetooth MAC address in the code before using the project.
2. Put the controller in pairing mode. Hold the pairing button at the top of the controller until the Xbox light flashes rapidly.
3. When using a different ESP32 board, update the `board` setting in `platformio.ini` and adjust the serial pin configuration.
4. The lower-left and lower-right motors are linked and can only operate together.

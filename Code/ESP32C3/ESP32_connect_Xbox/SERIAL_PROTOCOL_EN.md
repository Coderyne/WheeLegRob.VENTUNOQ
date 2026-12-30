# Xbox Controller Serial Communication Protocol

## Overview

After connecting to an Xbox Series X controller over Bluetooth Low Energy (BLE), the ESP32-C3 packs the stick, trigger, and button data into an 11-byte binary frame. It sends one frame approximately every 10 ms over Serial1 (GPIO 21 TX / GPIO 20 RX, 115200 baud, 8N1).

## Frame format

| Byte offset | Field | Type | Description |
|---------:|------|------|------|
| 0 | header[0] | uint8 | Fixed header byte `0x07` |
| 1 | header[1] | uint8 | Fixed header byte `0x21` |
| 2 | joyL_X | uint8 | Left stick X, normalized value −100 to 100, transmitted as 28 to 228 with a +128 offset |
| 3 | joyL_Y | uint8 | Left stick Y, normalized value −100 to 100, transmitted as 28 to 228 with a +128 offset |
| 4 | joyR_X | uint8 | Right stick X, normalized value −100 to 100, transmitted as 28 to 228 with a +128 offset |
| 5 | joyR_Y | uint8 | Right stick Y, normalized value −100 to 100, transmitted as 28 to 228 with a +128 offset |
| 6 | trig_L | uint8 | Left trigger LT, range 0 to 100 |
| 7 | trig_R | uint8 | Right trigger RT, range 0 to 100 |
| 8 | buttons_1 | uint8 | Button group 1, packed as a bit field |
| 9 | buttons_2 | uint8 | Button group 2, packed as a bit field |
| 10 | checksum | uint8 | Low 8 bits of the sum of the first 10 bytes |

## Button bit fields

### buttons_1 (byte 8)

| Bit | Button | Description |
|--:|------|------|
| 0 | A | 1 when pressed |
| 1 | LB | Left bumper |
| 2 | RB | Right bumper |
| 3 | Xbox | Xbox Guide button |
| 4 | - | Reserved |
| 5 | - | Reserved |
| 6 | - | Reserved |
| 7 | - | Reserved |

### buttons_2 (byte 9)

| Bit | Button | Description |
|--:|------|------|
| 0 | B | 1 when pressed |
| 1 | X | 1 when pressed |
| 2 | Y | 1 when pressed |
| 3 | - | Reserved |
| 4 | - | Reserved |
| 5 | - | Reserved |
| 6 | - | Reserved |
| 7 | - | Reserved |

## Stick value conversion

Raw stick values are `uint16_t` (0 to 65535), with a center value of approximately 32768. The sender normalizes them to −100 to 100 and adds 128 before writing them to the frame.

### Encoding on the sender (ESP32)

```
joy_value = (int)((raw - 32768.0) / 32768.0 * 100.0)  // X axis
joy_value = -(int)((raw - 32768.0) / 32768.0 * 100.0) // Y axis (inverted)
frame_byte = (uint8_t)(joy_value + 128)
```

- The Y axis is inverted. **Up is positive (byte > 128), and down is negative (byte < 128).**
- On the X axis, **right is positive (byte > 128), and left is negative (byte < 128).**

### Decoding on the receiver

```
joy_value = (int)frame_byte - 128   // Range -100 to 100. Positive = right/up, negative = left/down.
```

## Trigger value conversion

Raw trigger values are `uint16_t` (0 to 1023). The sender normalizes them to 0 to 100 and writes them to the frame.

```
trig_value = (int)(raw / 1023.0 * 100.0)
frame_byte = (uint8_t)(trig_value)  // Write the normalized value directly, with no offset.
```

## Checksum calculation

```cpp
uint16_t checksum = 0;
for (int i = 0; i < 10; i++) {
    checksum += data[i];
}
data[10] = (uint8_t)(checksum & 0xFF);  // Keep the low 8 bits.
```

To verify the checksum, sum the first 10 bytes, keep the low 8 bits, and compare them with `data[10]`. Discard carry bits without folding them back into the sum.

## Complete frame example

This frame represents centered sticks, released triggers, and no buttons pressed.

```
07 21 80 80 80 80 00 00 00 00 28
│     │  │  │  │  │  │  │  │  └─ checksum
│     │  │  │  │  │  │  │  └──── buttons_2 = 0 (B/X/Y released)
│     │  │  │  │  │  │  └─────── buttons_1 = 0 (A/LB/RB/Xbox released)
│     │  │  │  │  │  └────────── trig_R = 0
│     │  │  │  │  └───────────── trig_L = 0
│     │  │  │  └──────────────── joyR_Y = 0x80 (128, centered)
│     │  │  └─────────────────── joyR_X = 0x80 (128, centered)
│     │  └────────────────────── joyL_Y = 0x80 (128, centered)
│     └───────────────────────── joyL_X = 0x80 (128, centered)
└─────────────────────────────── header
```

The checksum sum is `0x07 + 0x21 + 0x80×4 + 0 + 0 + 0 + 0 = 0x07 + 0x21 + 0x200 = 0x228`. The low 8 bits are `0x28`.

## Bidirectional communication

The protocol supports data exchange in both directions.

- **Outbound (ESP32 → peer).** The ESP32 sends the 11-byte frame above every 10 ms.
- **Inbound (peer → ESP32).** The peer sends a frame in the same format with header `0x07 0x21`. When the ESP32 detects the header, it triggers 250 ms of controller vibration, with a 300 ms cooldown to prevent repeated triggers.

The first two header bytes are sufficient to trigger vibration. Subsequent bytes have no effect on the trigger.

## Disconnect and stale-data behavior

In either of the cases below, the ESP32 replaces live controller data with **neutral-input frames at the same approximate 100 Hz rate**. The receiving device should treat the current inputs as zero.

```
07 21 80 80 80 80 00 00 00 00 28
```

- The stick fields (bytes 2–5) are set to `0x80`, which represents centered sticks and decodes to zero.
- Trigger fields (bytes 6–7) and button fields (bytes 8–9) are set to `0x00`.
- The checksum (byte 10) uses the same calculation and is `0x28`.
- The frame is identical to one from a connected, idle controller. The receiver **cannot distinguish a disconnected or stalled controller from an idle one using frame contents alone**. It can use continued frame reception and timeouts to monitor the serial link.

### Trigger conditions

1. **BLE disconnect.** The BLE link is down and `isConnected()` returns false. The ESP32 keeps sending neutral-input frames until reconnection succeeds. If more than two reconnection attempts fail, the ESP32 restarts automatically.
2. **Stale data.** The BLE link is still up, but no new controller notification has arrived for more than **500 ms** (`getReceiveNotificationAt()` stops advancing). The ESP32 handles this as a disconnect.
   - It sends neutral-input frames.
   - It disconnects the current BLE link and lets the driver reconnect automatically using the same recovery procedure.
   - If no new data arrives for more than **5000 ms**, the ESP32 restarts as a fallback.

> During normal use, the controller sends HID notifications continuously at intervals well below 500 ms. After each reconnection, the ESP32 allows a 500 ms grace period for the first notification.

## Notes

- Frames are sent at approximately 100 Hz (one every 10 ms). The receiver handles debouncing and dead zones.
- The checksum covers only the first 10 bytes.
- Select, Start, Share, LS, RS, and the D-pad are currently omitted from the frame. Nine reserved bits are available for extensions, including bits 4–7 of `buttons_1` and bits 3–7 of `buttons_2`.

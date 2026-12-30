# WS2812 LED Patterns

Counting from the DIN input, the **outer LEDs** are LEDs 1, 2, 7, and 8. The **center LEDs** are LEDs 3 through 6.

| LED pattern | Meaning |
| --- | --- |
| All LEDs pulse yellow | Waiting for automatic calibration |
| All LEDs flash orange | Calibration in progress |
| All LEDs pulse green | Calibration complete, waiting for a stand request (READY) |
| Outer LEDs solid blue, center LEDs solid green | Xbox controller in control |
| Outer LEDs solid purple, center LEDs solid green | ROS2 in control |
| Outer LEDs flash yellow, center LEDs solid blue | Control source lost while standing, balance maintained |
| All LEDs pulse orange | Soft stop in progress, body lowering |
| All LEDs flash red rapidly | Chassis fault |
| All LEDs solid red | Emergency stop latched |
| All LEDs pulse blue | Diagnostic mode |

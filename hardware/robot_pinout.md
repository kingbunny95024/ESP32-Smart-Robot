# Robot pinout

Historical configuration; verify against wiring and latest source before powering hardware.

| Signal | GPIO |
|---|---:|
| PWMA (right) | 13 |
| AIN1 | 12 |
| AIN2 | 14 |
| PWMB (left) | 33 |
| BIN1 | 26 |
| BIN2 | 25 |
| STBY | 27 |
| TCA9548A RESET | 4 |
| SD CS | 5 |

TCA9548A address 0x70; channels 0–4 ToF (FL, ML, C, MR, FR); channels 5–6 AS5600; channel 7 unassigned. Confirm actual encoder sides. I2C bus pins, SD bus pins, IMU wiring and IR inputs need verification. RX battery monitor not installed in last reported configuration.

GPIO12 is a boot-strapping pin on classic ESP32. Check external levels during reset. Verify common ground, regulator output, motor stall current and motor voltage (2S reaches 8.4 V when fully charged). Use a suitable motor supply rather than assuming direct battery compatibility.

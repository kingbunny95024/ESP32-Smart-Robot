# Robot wiring (candidate)

Logical GPIO assignments from RX firmware. Confirm continuity on the physical board before powering motors. The earlier wiring draft swapped the motor labels and omitted channel 7.

| Circuit | GPIO or channel |
|---|---|
| TB6612FNG left PWM, IN1, IN2 | 13, 12, 14 |
| Right PWM, IN1, IN2 | 33, 26, 25 |
| STBY | 27; PWM 5 kHz, 8 bit |
| IR inputs in array order | 32, 34, 35, 36, 39 |
| TCA9548A 0x70 | SDA 21, SCL 22, reset 4 |
| VL53L0X 0x29 | channels 0 through 4: L90, L45, front, R45, R90 |
| AS5600 0x36 | channels 5 left, 6 right |
| IMU 0x68 | channel 7 |
| SD SPI 4 MHz | clock 18, MISO 19, MOSI 23, CS 5 |

Reported geometry: 43 mm wheels, 145 mm track. ToF arc radius 60 mm; center 98 mm ahead of axle, sensor height 42 mm. Verify effective wheel travel and turn scale. RX originally used MPU6050; replacement reported ID 0x70 on a board labeled 9250/6500. Confirm installed device; no verified magnetometer.

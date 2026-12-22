# Controller wiring (candidate)

| Function | ESP32 GPIO |
|---|---|
| Joystick axes | 34, 35 |
| Five-way resistor ladder | 32, external 10 k pull-up to 3.3 V |
| Battery sense | 36; leave disconnected pending [voltage verification](assembly.md) |
| Vibration driver / buzzer | 26 / 25 |
| MPU6050 | SDA 21, SCL 22, 3.3 V, common ground |
| TFT CS, DC, reset | 5, 2, 4 |
| TFT MOSI, SCLK, MISO | 23, 18, 19 |

[Active display setup](../firmware/config/User_Setup.h): ST7789 BGR, 240 x 320, rotation 1 for landscape, write 27 MHz, read 6 MHz. The earlier ILI9341 profile is not the installed configuration. Verify panel identity and actual MISO connection. Historical GPIO 27 switch and audio accessories are not required by this configuration.

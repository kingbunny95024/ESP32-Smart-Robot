# Transmitter pinout

Historical configuration; verify against physical wiring.

| Signal | GPIO |
|---|---:|
| Joystick X | 34 |
| Joystick Y | 35 |
| Joystick SW | 27 |
| Five-way ladder | 32 |
| Battery ADC | 36 |
| TFT CS | 5 |
| TFT SCLK | 18 |
| TFT MOSI | 23 |
| TFT DC | 2 |
| TFT RST | 4 |

Vibration driver, DFPlayer UART and any other output assignments pending. GPIO34–39 on classic ESP32 are input-only. Verify boot strapping and ADC range. The reported 20k/10k divider yields 2.8 V at 8.4 V nominal maximum; verify tolerances, ADC attenuation and calibration. TX power regulator reportedly MP1584 set to 5 V; confirm before connection.

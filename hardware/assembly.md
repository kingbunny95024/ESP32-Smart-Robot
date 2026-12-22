# Prototype assembly and uncertainties

Use the [BOM](BOM.csv), [RX pin map](robot_pinout.md), [TX pin map](transmitter_pinout.md) and [assembled prototype](../assets/images/physical-prototype.jpg). This is a functional wiring guide, not a production schematic or a purchase-ready kit.

## Power first

- Both targets are classic ESP32 development boards. The TX photograph shows an ESP-WROOM-32 module, not an exact carrier revision. Check the pin labels, flash size, boot straps (especially RX GPIO12) and power-input specification on each actual board. Use only one documented logic power source during bench work. See [Espressif's DevKitC example](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32/esp32-devkitc/user_guide.html#power-supply-options); do not assume another carrier has the same power path.
- Two independent 2S packs were reported. No verified RX regulator, protection circuit, driver current budget or pack wiring drawing is available. Keep packs disconnected for initial USB tests. Never feed pack voltage to GPIO or 3V3. Verify polarity, regulator output and common ground within each unit with power off for continuity tests. Do not connect the two units by ground for wireless operation.
- **Leave TX battery sense GPIO36 disconnected pending verification.** TX Config.h assumes 100k/100k, 3.2 to 4.2 V input. A full 8.4 V pack on that divider would put 4.2 V on the ADC. Do not wire that combination. Confirm the actual sense source and divider before relying on battery telemetry. See [ESP32 electrical limits](https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf).
- Verify TB6612FNG VM and motor stall current against motor and driver ratings before motor power. Use a separate rated motor power path with a disconnect; no motor load from GPIO. Confirm the TX vibration driver and buzzer interface before connecting. Verify 3.3 V logic and pull-ups on breakouts.

## Assembly order

1. Fit two N20 gearmotors to a rigid chassis with 43 mm wheels and 145 mm nominal track. Center one diametric magnet on each axle opposite its AS5600. Check free rotation and independent encoder signs. Reported shell is 185 mm long, 40 mm thick, 170 mm wide at rear. Axle is 25 mm forward of rear edge; caster and IR bar are 60 and 33 mm behind nose. These are reference measurements, not manufacturing tolerances.
2. Mount the IR bar facing the floor and five VL53L0X boards on the nose as in the RX pin map. Connect each range board and encoder to its own mux channel. Secure RX IMU X forward, Y left, components up. Check Sensor Test ID: original MPU6050 versus replacement reporting 0x70 remains unresolved.
3. With motor power off, wire driver control and standby, mux, IR and SPI SD. Confirm channel order in Sensor Test before connecting motors. Confirm motor polarity with raised wheels. Do not assume the old motor channel labels are correct.
4. Fit the TX screen, gimbal and resistor ladder. Use the active ST7789 setup; panel controller and MISO connection still need physical confirmation. Mount TX MPU6050 rigidly behind the screen, inverted, X forward and Y right as viewed from the front. Follow [commissioning](../docs/installation.md).

No cleared printable chassis, enclosure, magnet carriers, wheel CAD, wiring drawing or assembly STL is supplied. The render mesh is not a fabrication model. Missing identifiers: both carrier revisions, RX module marking and ID, panel part number, motor gear ratio/voltage/stall current, IR board, regulator and battery sense circuit. Check these before duplicating the mechanical or battery build.

# Installation (pending verified firmware)

This documentation package is not flashable. First obtain original TX/RX sketches and preserve their untouched versions. Confirm exact board, Arduino core and library versions. Historical dependencies: Arduino ESP32 core 3.0.x, TFT_eSPI, Pololu VL53L0X, Wire, SPI, SD.

When verified sketches arrive, place them in firmware/RX_Robot/RX_Robot.ino and firmware/TX_Controller/TX_Controller.ino. Apply display setup from firmware/config after backing up existing library configuration. Configure peer addresses in local ignored settings. Compile each sketch separately. Upload RX then TX, with motors disabled or wheels raised, and execute tests/test_plan.md before driving.

No dependency version is certified, and no upload should be attempted using this documentation-only package.

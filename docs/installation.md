# Build and commission

Use two classic ESP32 boards, not ESP32-S3. See [build evidence](../tests/test_results.md) for dependency versions. Install esp32:esp32@3.3.11, Pololu VL53L0X 1.3.1 and TFT_eSPI 2.5.43 in an isolated Arduino environment. Keep the bundled Fusion sources and notices. In the isolated TFT_eSPI copy select [User_Setup.h](../firmware/config/User_Setup.h) as its User_Setup.h; verify User_Setup_Select.h includes it. Do not overwrite another project's display setup.

From the repository root:

~~~sh
arduino-cli compile --clean --fqbn esp32:esp32:esp32 --verbose firmware/RX_Robot
arduino-cli compile --clean --fqbn esp32:esp32:esp32 --verbose firmware/TX_Controller
~~~

Use the pinned platform. Core 4.0.0 failed to build TX; see the test results.

1. Confirm both [RX](../hardware/robot_pinout.md) and [TX](../hardware/transmitter_pinout.md) wiring and actual board variants. Disconnect motor power. Identify each USB port with arduino-cli board list.
2. Only after successful builds, upload RX using Arduino IDE (ESP32 Dev Module, correct RX port). Read Robot MAC from Serial Monitor at 115200 baud.
3. In a private working copy replace the six zero bytes of ROBOT_MAC in firmware/TX_Controller/Config.h with the RX station MAC bytes in displayed order. Never commit this value. Run the TX command above again with --upload --port COMx added before the sketch path, substituting the actual TX port. The distributed placeholder cannot drive the robot.
4. Confirm link and neutral inputs, then follow [calibration](calibration.md) and the [bench plan](../tests/test_plan.md).

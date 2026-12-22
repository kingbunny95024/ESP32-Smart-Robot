# Build and commission

Target: two classic ESP32 boards, ESP32 Dev Module (esp32:esp32:esp32, default options). No S3 or PSRAM requirement. Use [Arduino CLI 1.5.1](https://github.com/arduino/arduino-cli/releases/tag/v1.5.1). Start at the firmware branch root. Check [assembly restrictions](../hardware/assembly.md) before connecting anything.

## Isolated build

In PowerShell, with the CLI on PATH, use a new empty temporary workspace outside this repository. This keeps the display configuration out of your global Arduino installation. Requires network access for installation. For Linux see the [same pins in CI](../.github/workflows/build.yml).

~~~powershell
$work = Join-Path ([IO.Path]::GetTempPath()) ([guid]::NewGuid().ToString())
$env:ARDUINO_DIRECTORIES_DATA = "$work/data"
$env:ARDUINO_DIRECTORIES_DOWNLOADS = "$work/downloads"
$env:ARDUINO_DIRECTORIES_USER = "$work/user"
$env:ARDUINO_BUILD_CACHE_PATH = "$work/cache"
$env:ARDUINO_BOARD_MANAGER_ADDITIONAL_URLS = "https://espressif.github.io/arduino-esp32/package_esp32_index.json"
arduino-cli version
arduino-cli core update-index
arduino-cli core install esp32:esp32@3.3.11
arduino-cli lib update-index
arduino-cli lib install "VL53L0X@1.3.1" "TFT_eSPI@2.5.43"
Copy-Item firmware/config/User_Setup.h "$work/user/libraries/TFT_eSPI/User_Setup.h" -Force
arduino-cli core list
arduino-cli lib list
arduino-cli compile --clean --fqbn esp32:esp32:esp32 --verbose --build-path "$work/RX_Robot" firmware/RX_Robot
arduino-cli compile --clean --fqbn esp32:esp32:esp32 --verbose --build-path "$work/TX_Controller" firmware/TX_Controller
~~~

Stop on any error. Verify Pololu VL53L0X and Bodmer TFT_eSPI were selected. Use bundled Fusion; no extra IMU library. Confirm User_Setup_Select.h includes User_Setup.h: ST7789, BGR, 240 x 320, rotation 1, SPI write 27 MHz/read 6 MHz. See [TX pins](../hardware/transmitter_pinout.md). Do not substitute the earlier ILI9341 profile or core 4.0.0. [Build results](../tests/test_results.md).

## Private pairing and flash

1. Disconnect motor power and packs. Connect one board by USB at a time, run `arduino-cli board list` and identify each port by unplugging it. Substitute the actual port names below. Use the same PowerShell session.
2. For RX only: `arduino-cli upload --fqbn esp32:esp32:esp32 --port COM_RX --input-dir "$work/RX_Robot" firmware/RX_Robot`. Run `arduino-cli monitor --port COM_RX --config baudrate=115200`, reset RX and read **Robot MAC:** (Wi-Fi station, not Bluetooth or TX). Close the monitor.
3. Run `New-Item -ItemType Directory "$work/private"` then `Copy-Item firmware/TX_Controller "$work/private/TX_Controller" -Recurse`. Open `$work/private/TX_Controller/Config.h`, not the tracked file.
4. In the private Config.h only, replace the six zeros of ROBOT_MAC with the six colon-separated RX hex pairs in order, each prefixed by 0x and separated by commas. Example only: 02:11:22:33:44:55 becomes `{0x02,0x11,0x22,0x33,0x44,0x55}`. Keep leading zeros. Never publish the value, private files, binary or serial logs.
5. With TX connected, rebuild that private sketch and upload **only after compilation succeeds**:

~~~powershell
arduino-cli compile --clean --fqbn esp32:esp32:esp32 --build-path "$work/paired-build" "$work/private/TX_Controller"
arduino-cli upload --fqbn esp32:esp32:esp32 --port COM_TX --input-dir "$work/paired-build" "$work/private/TX_Controller"
~~~

6. Power both logic boards. Match Wi-Fi channels; ESP-NOW is unencrypted and RX selects the first valid sender. Test one pair in isolation. If OFFLINE check the local address, radio channel and [protocol](esp_now_protocol.md). The zero placeholder is not usable for driving. Follow [calibration](calibration.md), [bench checks](../tests/test_plan.md) and [troubleshooting](troubleshooting.md).

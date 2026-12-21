# Version matrix and evidence

| Milestone | RX / TX | Evidence |
|---|---|---|
| Documentation baseline 063b2fc | No paired source on main at that revision | Not a firmware release |
| Earlier prototype | Exact flashed revisions not recorded | Owner observations below, not reproducible build IDs |
| Unreleased candidate | [RX_Robot](../firmware/RX_Robot/RX_Robot.ino) + [TX_Controller](../firmware/TX_Controller/TX_Controller.ino) | Matching v2 layouts and mode interfaces; hardware pending |

The candidate combines Motion Control, revised close-wall avoidance and the restored RC radar. Use both halves together. Older standalone sketches and backup snapshots are not certified alternatives.

## Hardware evidence

All [bench tests](test_plan.md) remain pending for this exact pair. No hardware was flashed in the release audit.

| Area | Earlier owner observations | Required retest |
|---|---|---|
| RC and Settings | Link, joystick, five-way input and two-motor driving reported working | Both wheel signs, idle, link loss and restored radar |
| Sensor Test and Horizon | Encoder-driven wheels, IMU attitude and IR display reported working | Independent wheel counts, axis signs and installed IMU identity |
| Motion Control | Replacement TX MPU6050 calibrated; tilt drive worked, taps caused disarming | Neutral, tilt limits, tap handling, stop and reconnect |
| Line Follow | Full speed reported with P 125, I 0, D 30 | Repeat on known track |
| Line + Obstacle | Tracking improved; bypass not established | Both curve directions and reacquisition |
| Obstacle Avoidance | Earlier close approach caused immediate PATH BLOCKED | Recent recovery change unverified |
| Shape and Ghost | Indoor operation reported; false stops under brighter lighting | Measure accuracy and check invalid range behavior |
| SD storage | Route use reported, persistence not demonstrated | Save, restart, reload and compare; repeat without card |

## Clean builds on ESP32 core 3.3.11

Arduino CLI 1.5.1, esp32:esp32:esp32, default options, separate clean build directories. [Commands](../docs/installation.md). No SPI alias or renderer edits. Both commands exited 0.

| Sketch | Flash bytes / 1,310,720 | Global RAM bytes / 327,680 | External library |
|---|---:|---:|---|
| RX | 1,045,833 (79%) | 82,516 (25%) | VL53L0X 1.3.1 |
| TX | 1,151,639 (87%) | 122,636 (37%) | TFT_eSPI 2.5.43 |

## Earlier compatibility test: core 4.0.0

Arduino CLI 1.5.1, esp32:esp32:esp32 (ESP32 Dev Module, default options), esp32 platform 4.0.0. TX retry used --build-property "compiler.cpp.extra_flags=-DVSPI_HOST=SPI3_HOST". Bundled Fusion revision a8d7224f36a0ec82345ef49a3db50e65f8d3bab8. Compiling the zero peer placeholder does not test pairing.

| Clean build | Result |
|---|---|
| RX | Pass: 1,115,141 / 1,310,720 flash bytes; 85,804 / 327,680 global RAM bytes |
| TX without --build-property | Failed: TFT_eSPI_ESP32.c:40, VSPI_HOST undeclared |
| TX with SPI alias | Failed at link: .dram0.bss overflowed dram0_0_seg by 1,360 bytes. No usable binary. |

Both selected Preferences, FS, SPI, WiFi, Networking and Wire 4.0.0. RX also selected SD 4.0.0 and Pololu VL53L0X 1.3.1; TX selected SPIFFS 4.0.0 and TFT_eSPI 2.5.43. Link map: sharedRobotModel static renderer occupies 0xfbec bytes.

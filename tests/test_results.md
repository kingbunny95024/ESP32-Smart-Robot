# Version matrix and evidence

| Milestone | RX / TX | Evidence |
|---|---|---|
| Documentation baseline 063b2fc | No paired source on main at that revision | Not a firmware release |
| Earlier prototype | Exact flashed revisions not recorded | Owner observations below, not reproducible build IDs |
| Unreleased candidate | [RX_Robot](../firmware/RX_Robot/RX_Robot.ino) + [TX_Controller](../firmware/TX_Controller/TX_Controller.ino) | Matching v2 layouts and mode interfaces; hardware pending |

The candidate combines Motion Control, revised close-wall avoidance and the restored RC radar. Use both halves together. Older standalone sketches and backup snapshots are not certified alternatives.

## Hardware evidence

The owner identified the source folders as working on the original hardware. The entries below are owner observations, not independent passes or a record of the exact binary flashed. No hardware was flashed during review. [Bench checklist](test_plan.md) and [reproduction cases](cases.md).

| Mode | Original hardware | Public candidate hardware | Follow-up |
|---|---|---|---|
| RC Control | Verified joystick and motor response | Not tested | Restored radar, neutral and link loss A6 |
| Line Follow | Verified full speed P 125, I 0, D 30 | Not tested | Repeat on marked track |
| Line + Obstacle | Known issue: inconsistent bypass | Not tested | Both curve directions A2 |
| Shape Drawing | Indoor operation verified; bright-light false stops | Not tested | A3 and endpoint error |
| Obstacle Avoidance | Known issue: immediate PATH BLOCKED | Not tested | Latest recovery change A1 |
| Ghost Path | Indoor route use verified; false stops reported | Not tested | A3, A4, measure drift |
| Horizon | Verified attitude, encoder-driven wheels and IR display | Not tested | Axis, wheel and reset checks |
| Motion Control | Tilt drive verified; tap disarms reported | Not tested | Check latest response A5 |
| Sensor Test | Verified live sensor readings | Not tested | ID, channel and invalid-data checks |
| Settings | Verified five-way input and TX leveling | Not tested | Restart and verify saved settings |

## Fresh PR checkout

[755c7c16d55e5ffc5deb656cd1e665e0d8735e77](https://github.com/kingbunny95024/ESP32-Smart-Robot/commit/755c7c16d55e5ffc5deb656cd1e665e0d8735e77), Windows, Arduino CLI 1.5.1 (01f3d4f2b), ESP32 Dev Module defaults. Separate clean build paths, isolated data, user and cache directories. Core 3.3.11 and classic ESP32 tools extracted from checksum-checked cached packages; local library copies with the repository TFT setup. The fresh package download procedure and Linux CI were not exercised by this run.

~~~powershell
# $cli is the CLI executable; $i is the isolated temporary directory
foreach ($s in 'RX_Robot','TX_Controller') {
  & $cli compile --clean --fqbn esp32:esp32:esp32 --verbose --build-path "$i/$s" "firmware/$s"
}
~~~

| Sketch | Exit | Flash / 1,310,720 bytes | Global RAM / 327,680 bytes | Remaining static report |
|---|---:|---:|---:|---:|
| RX | 0 | 1,045,817 (79%) | 82,516 (25%) | 245,164 |
| TX | 0 | 1,151,623 (87%) | 122,636 (37%) | 205,044 |

The linker report is not runtime heap or task stack headroom. Each flash result was 16 bytes lower than the earlier run below; no cause attributed. Both used FS, SPI, Preferences, WiFi, Networking and Wire 3.3.11. RX used SD 3.3.11 and VL53L0X 1.3.1; TX used SPIFFS 3.3.11 and TFT_eSPI 2.5.43. CI status: not run in this review.

### Comparison with the owner's working folders

After normalizing line endings and trailing whitespace, the included RX firmware matches. TX Config.h replaces the peer MAC with zeros and Display.cpp replaces the menu author handle with Smart Robot. Entry sketches were renamed for their new Arduino folders. The TX copy omits HandFollow and TouchControl source pairs, duplicate TXMode_MainMenu.h.h and the stale TFT_eSPI_User_Setup.h. Use firmware/config/User_Setup.h. The public tree includes bundled Fusion with notices, not private test files, tools or backups.

## Earlier clean builds on ESP32 core 3.3.11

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

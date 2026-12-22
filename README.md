# ESP32 Smart Robot & Wireless Controller

> [!WARNING]
> **TX battery sensing is unverified. Keep the 2S pack disconnected and leave GPIO36 (VP) unconnected on new builds.**
> The firmware assumes a 2:1 divider, but the actual wiring is unknown. Across a fully charged 8.4 V pack, that divider would put 4.2 V on GPIO36 and could damage the ESP32. Do not rely on the battery gauge.
> Use USB only for initial logic checks, with motor power disconnected. Verify the sense point, resistor values and maximum pin voltage before connecting battery power. See [power checks](hardware/assembly.md) and [ESP32 electrical limits](https://documentation.espressif.com/esp32_datasheet_en.pdf).

Two classic ESP32 boards form a handheld ESP-NOW controller (TX) and a two-N20 differential-drive robot (RX). The controller shows live range, encoder and attitude data. This is a prototype for builders comfortable checking motor wiring and calibrating sensors, not an ESP32-S3 balancing robot.

**Review candidate, not a release.** The original hardware works according to its builder. The public pair has not been bench-tested. Start with motor power disconnected.

## Quick start

1. Start with the [parts list](hardware/BOM.csv), [assembly notes](hardware/assembly.md) and [RX](hardware/robot_pinout.md) and [TX](hardware/transmitter_pinout.md) pin maps. Confirm your parts before ordering.
2. [Build both sketches](docs/installation.md) with CLI 1.5.1 and ESP32 core 3.3.11. TX failed with core 4.0.0. Set your own RX MAC locally before pairing.
3. With motor power disconnected, try the [first-use test](tests/test_plan.md). [Report what worked](CONTRIBUTING.md), including failures.

## Known limits

- Bright light previously caused false stops. Close-wall avoidance and track reacquisition need retesting. See [modes](docs/operating_modes.md), [evidence](tests/test_results.md) and [open test cases](tests/cases.md).
- No production CAD or verified power schematic is included. The [architecture](docs/architecture.md) and [radio protocol](docs/esp_now_protocol.md) describe firmware behavior, not certified wiring.
- [Calibration](docs/calibration.md) and [troubleshooting](docs/troubleshooting.md) are part of commissioning. Do not run unattended.

<p align="center">
  <img src="assets/images/smart-robot-cover.png" alt="Promotional perspective view of the ESP32 Smart Robot and handheld controller" width="440">
</p>
<p align="center"><em>Promotional project visual — not a firmware validation record.</em></p>

## Project Gallery

### Physical prototype

<p align="center">
  <img src="assets/images/physical-prototype.jpg" alt="Physical robot and handheld controller held outdoors" width="420">
</p>

The supplied physical prototype photo shows the assembled robot enclosure and custom handheld transmitter. The promotional visuals below are illustrative and may depict configurations or display states not present in the physical prototype.

### Promotional visuals

<p align="center">
  <img src="assets/images/smart-robot-top-view.png" alt="Promotional top view of robot and controller" width="300">
  <img src="assets/images/smart-robot-cinematic.png" alt="Dark cinematic promotional view" width="300">
</p>

### Project showcase video

[Watch or download the project showcase (MP4, 1080p, approximately 15 seconds)](assets/videos/smart-robot-demo.mp4).

The gallery and showcase are visual project material, not independent evidence of firmware completeness or hardware test results.

## License

[MIT](LICENSE) covers original firmware code only. Fusion retains its bundled notices. The creator [authorized publication of the Horizon grid](docs/grid-provenance.md) in this project; it is excluded from MIT. No license is granted here for artwork, media or hardware designs.

## Author

**Rama Raju Vittal Budatha**

Robotics | Embedded Systems | ESP32 | FPV & RC Systems

GitHub: [kingbunny95024](https://github.com/kingbunny95024)

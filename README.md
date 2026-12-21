# ESP32 Smart Robot & Wireless Controller

**A multi-mode mobile robotics platform with a custom handheld controller, ESP-NOW communication and autonomous obstacle avoidance.**

Developed by **Rama Raju Vittal Budatha**  
GitHub: [@kingbunny95024](https://github.com/kingbunny95024)

**Project status:** Hardware prototype / Active firmware development

**Paired firmware candidate:** [Build and configure](docs/installation.md) | [Version matrix and evidence](tests/test_results.md). Both sketches compile on ESP32 core 3.3.11. Configure the RX MAC locally before use. Bench validation of this copy is pending.

<p align="center">
  <img src="assets/images/smart-robot-cover.png" alt="Promotional perspective view of the ESP32 Smart Robot and handheld controller" width="440">
</p>
<p align="center"><em>Promotional project visual — not a firmware validation record.</em></p>

## Overview

The ESP32 Smart Robot is a custom-built mobile robotic platform designed to explore autonomous navigation, wireless robot control, real-time sensor visualization and embedded systems engineering.

The system consists of two independently powered ESP32 units: a mobile robot (RX) and a custom handheld transmitter (TX). The robot uses multiple distance sensors, wheel encoders, an inertial measurement unit and differential-drive motors. The transmitter provides joystick control, a graphical TFT interface and a menu-driven operating mode system.

The project aims to combine multiple robotics applications into one expandable hardware platform.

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

## System architecture

The handheld ESP32 sends joystick or tilt commands and mode settings over ESP-NOW. The robot ESP32 controls two N20 motors through a TB6612FNG and returns telemetry. Its sensor task samples five VL53L0X modules, two AS5600 encoders, an IMU and five IR inputs. Ghost Path uses microSD for routes. This is the differential-drive robot, not a balancing platform.

## Hardware and setup

- [BOM](hardware/BOM.csv), [RX wiring](hardware/robot_pinout.md), [TX wiring](hardware/transmitter_pinout.md)
- [RX sketch](firmware/RX_Robot/RX_Robot.ino) and [TX sketch](firmware/TX_Controller/TX_Controller.ino) form a pair. Configure the peer locally before use.
- [Installation](docs/installation.md), [packet layout](docs/esp_now_protocol.md), [modes](docs/operating_modes.md), [test evidence](tests/test_results.md)

## Safety and Testing

- Use a suitable voltage regulator, battery protection system and motor supply.
- Verify wiring and power requirements before connecting batteries.
- Test motor direction with the wheels lifted off the ground.
- Validate communication-loss motor stopping before driving.
- Confirm distance sensor readings before enabling autonomous operation.
- Do not operate unverified autonomous modes around people or fragile objects.

## Project Documentation

- [Hardware bill of materials](hardware/BOM.csv)
- [Robot pinout](hardware/robot_pinout.md) and [transmitter pinout](hardware/transmitter_pinout.md)
- [Operating modes](docs/operating_modes.md) and [ESP-NOW protocol](docs/esp_now_protocol.md)
- [Installation](docs/installation.md), [calibration](docs/calibration.md) and [troubleshooting](docs/troubleshooting.md)
- [Bench validation plan](tests/test_plan.md) and [test results](tests/test_results.md)
- [Development roadmap](docs/roadmap.md)

## About the Project

This project is a practical exploration of robotics, embedded systems, electronics, wireless communication and mechanical integration.

The goal is to develop a modular robotic platform that can evolve through incremental firmware and hardware improvements.

## License

[MIT](LICENSE) covers original firmware code only. Fusion retains its bundled notices. The Horizon grid in RobotBackdrop.h is excluded; its original source and redistribution permission are unverified. No license is granted here for artwork, media or hardware designs.

## Author

**Rama Raju Vittal Budatha**

Robotics | Embedded Systems | ESP32 | FPV & RC Systems

GitHub: [kingbunny95024](https://github.com/kingbunny95024)

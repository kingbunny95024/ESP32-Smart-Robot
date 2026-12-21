# ESP32 Smart Robot & Wireless Controller

**A multi-mode mobile robotics platform with a custom handheld controller, ESP-NOW communication and autonomous obstacle avoidance.**

Developed by **Rama Raju Vittal Budatha**  
GitHub: [@kingbunny95024](https://github.com/kingbunny95024)

**Project status:** Hardware prototype / Active firmware development

**Current publication:** Documentation baseline only. The latest RX and TX sketches are not yet included or compile-verified. This repository is not currently flashable.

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

## Key Features

- Dual ESP32 architecture with ESP-NOW wireless communication.
- Differential-drive chassis using N20 geared DC motors.
- Five VL53L0X Time-of-Flight sensors arranged in a 180-degree front-facing arc.
- TCA9548A eight-channel I2C multiplexer.
- Dual AS5600 magnetic wheel encoders.
- MPU6050 inertial measurement unit.
- Bottom-mounted infrared sensor array.
- Custom handheld controller with a 2.8-inch ILI9341 TFT display.
- Joystick control and five-way menu navigation.
- Radar-style distance visualization under development.
- Haptic and audio feedback hardware.
- MicroSD-based sensor data logging.
- Expandable multi-mode firmware architecture.

## Hardware Components

### Robot (RX)

| Component | Quantity |
|---|---:|
| ESP32 development board | 1 |
| N20 geared DC motor | 2 |
| TB6612FNG motor driver | 1 |
| VL53L0X ToF sensor | 5 |
| TCA9548A I2C multiplexer | 1 |
| AS5600 magnetic encoder | 2 |
| MPU6050 IMU | 1 |
| 6M5 IR sensor array | 1 |
| MicroSD card module | 1 |
| 2S 7.4V 2600mAh Li-ion battery pack | 1 |

### Handheld Transmitter (TX)

| Component | Quantity |
|---|---:|
| ESP32 development board | 1 |
| 2.8-inch ILI9341 SPI TFT display | 1 |
| DJI gimbal joystick | 1 |
| Five-way navigation switch | 1 |
| Vibration motor | 1 |
| DFPlayer Mini | 1 |
| 1W speaker | 1 |
| MP1584 buck converter | 1 |
| 2S 7.4V 2600mAh Li-ion battery pack | 1 |

## Operating Modes and Development Status

| Function | Status |
|---|---|
| Standalone autonomous obstacle avoidance | Previously reported hardware tested |
| Motor direction and speed control | Previously reported hardware tested |
| ESP-NOW basic communication | Previously reported prototype tested |
| Integrated remote-control mode | Under development |
| Radar visualization | Prototype / UI refinement |
| Line following with PID | Planned |
| Encoder-based odometry | Planned |
| Ghost-path recording and replay | Planned |
| Advanced autonomous navigation | Planned |
| Additional multi-mode functionality | Planned |
| Experimental Wi-Fi sensing | Research concept |

The project targets more than ten operating modes. Planned functionality is not represented as completed or validated. Historical prototype results have not been independently reproduced against a recovered firmware commit.

## System Architecture

The transmitter collects joystick and navigation inputs and sends control commands to the robot through ESP-NOW.

The robot reads its onboard sensors, processes motor commands and returns telemetry to the transmitter.

The transmitter is designed to visualize sensor information and provide feedback through its TFT display, vibration motor and audio system.

See [system architecture](docs/architecture.md) for the logical block diagram.

## Development Environment

- Arduino IDE
- Arduino C/C++
- Espressif ESP32 Arduino Core
- TFT_eSPI by Bodmer
- VL53L0X library by Pololu
- ESP-NOW
- Wire, SPI and SD libraries

The historical firmware baseline targeted ESP32 Arduino Core 3.0.x. Exact tested dependency versions will be documented after build verification.

## Robot Motor Driver Pinout

| TB6612FNG Signal | ESP32 GPIO |
|---|---:|
| PWMA — Right motor | 13 |
| AIN1 | 12 |
| AIN2 | 14 |
| PWMB — Left motor | 33 |
| BIN1 | 26 |
| BIN2 | 25 |
| STBY | 27 |

## I2C Multiplexer Configuration

TCA9548A I2C address: 0x70.

| Channel | Connected device |
|---|---|
| 0 | Front-left VL53L0X |
| 1 | Mid-left VL53L0X |
| 2 | Centre VL53L0X |
| 3 | Mid-right VL53L0X |
| 4 | Front-right VL53L0X |
| 5 | Wheel encoder |
| 6 | Wheel encoder |
| 7 | Available for expansion |

The multiplexer reset signal is assigned to GPIO 4.

## Transmitter Pinout

| Function | ESP32 GPIO |
|---|---:|
| Joystick X | 34 |
| Joystick Y | 35 |
| Joystick switch | 27 |
| Five-way analog switch | 32 |
| Battery voltage measurement | 36 |
| TFT chip select | 5 |
| TFT SPI clock | 18 |
| TFT MOSI | 23 |
| TFT data/command | 2 |
| TFT reset | 4 |

Remaining peripheral pin assignments will be documented against the final firmware and physical wiring.

## Installation

Once the verified firmware files are available:

1. Install Arduino IDE and the Espressif ESP32 board package.
2. Install TFT_eSPI and the Pololu VL53L0X library.
3. Configure the TFT_eSPI library using the supplied display setup file.
4. Configure the ESP-NOW peer addresses for your own ESP32 devices.
5. Open the RX_Robot Arduino sketch.
6. Select the correct ESP32 board and serial port, then compile and upload.
7. Open the TX_Controller Arduino sketch and repeat the process.
8. Perform sensor, motor and communication tests before operating the robot.

Full-system operation is subject to firmware and hardware integration testing.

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
- [Operating modes](docs/operating_modes.md) and [ESP-NOW protocol proposal](docs/esp_now_protocol.md)
- [Installation](docs/installation.md), [calibration](docs/calibration.md) and [troubleshooting](docs/troubleshooting.md)
- [Bench validation plan](tests/test_plan.md) and [test results](tests/test_results.md)
- [Development roadmap](docs/roadmap.md)

## Roadmap

- Establish a stable remote-control firmware baseline.
- Refine the radar display and transmitter interface.
- Implement and verify communication-loss fail-safe behaviour.
- Integrate wheel encoder feedback and IMU measurements.
- Implement line following and PID control.
- Develop path recording and replay.
- Expand autonomous navigation functionality.
- Publish complete hardware documentation, photographs and demonstration videos.

## About the Project

This project is a practical exploration of robotics, embedded systems, electronics, wireless communication and mechanical integration.

The goal is to develop a modular robotic platform that can evolve through incremental firmware and hardware improvements.

## License

License selection is pending. Public visibility does not grant an open-source license. A license will be included before public firmware source-code distribution.

## Author

**Rama Raju Vittal Budatha**

Robotics | Embedded Systems | ESP32 | FPV & RC Systems

GitHub: [kingbunny95024](https://github.com/kingbunny95024)

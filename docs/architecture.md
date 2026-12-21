# Architecture

TX samples joystick and navigation inputs, selects the operating mode and sends commands via ESP-NOW. RX validates commands, reads sensors and controls the TB6612FNG differential drive. Telemetry returns to the TFT and haptic/audio feedback system.

```mermaid
flowchart LR
  Inputs[Joystick and navigation] --> TX[TX ESP32]
  TX --> TFT[TFT and feedback]
  TX <-->|ESP-NOW| RX[RX ESP32]
  RX --> Driver[TB6612FNG]
  Driver --> Motors[N20 motors]
  RX <--> Mux[TCA9548A]
  Mux --> ToF[5 ToF sensors]
  Mux --> Encoder[2 AS5600 encoders]
  Mux <--> IMU[RX IMU]
  Tilt[MPU6050] --> TX
  RX --> SD[SD logging]
  IR[IR array] --> RX
```

This is a logical architecture, not an electrical schematic. The intended control state machine must start disabled, enable only after valid commands and stop upon link loss or invalid input. Verify independent supply arrangements for RX and TX.

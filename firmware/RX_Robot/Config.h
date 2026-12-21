#pragma once

#include <Arduino.h>

constexpr uint8_t PIN_MOTOR_LEFT_PWM = 13;
constexpr uint8_t PIN_MOTOR_LEFT_IN1 = 12;
constexpr uint8_t PIN_MOTOR_LEFT_IN2 = 14;
constexpr uint8_t PIN_MOTOR_STANDBY = 27;
constexpr uint8_t PIN_MOTOR_RIGHT_IN1 = 26;
constexpr uint8_t PIN_MOTOR_RIGHT_IN2 = 25;
constexpr uint8_t PIN_MOTOR_RIGHT_PWM = 33;

constexpr uint16_t MOTOR_PWM_FREQUENCY_HZ = 5000;
constexpr uint8_t MOTOR_PWM_RESOLUTION_BITS = 8;
constexpr int MOTOR_PWM_MAX = 255;
// The tested transmitter reports positive X for a physical left deflection.
constexpr int RC_STEERING_DIRECTION = -1;

constexpr uint16_t RX_LINK_TIMEOUT_MS = 650;
constexpr uint16_t RX_LINE_LINK_TIMEOUT_MS = 300;
constexpr uint16_t RX_TELEMETRY_INTERVAL_MS = 100;

constexpr uint8_t PIN_I2C_SDA = 21;
constexpr uint8_t PIN_I2C_SCL = 22;
constexpr uint8_t PIN_TCA_RESET = 4;
constexpr uint8_t TCA9548A_ADDRESS = 0x70;

constexpr uint8_t LINE_SENSOR_COUNT = 5;
constexpr uint8_t PIN_LINE_SENSORS[LINE_SENSOR_COUNT] = {32, 34, 35, 36, 39};
// Keep the legacy raw packet convention: a set bit means the module GPIO is
// HIGH. The line controller converts these raw bits to active-black bits.
constexpr uint8_t LINE_SENSOR_REPORTED_LEVEL = HIGH;

constexpr uint8_t TOF_SENSOR_COUNT = 5;
constexpr uint8_t TOF_MUX_CHANNELS[TOF_SENSOR_COUNT] = {0, 1, 2, 3, 4};
constexpr uint8_t TOF_I2C_ADDRESS = 0x29;
// User's raw readings at actual 100, 200 and 300 mm; ordered CH0..CH4.
// These are provisional until rechecked with the updated sensor driver.
constexpr uint16_t TOF_CALIBRATION_RAW_MM[TOF_SENSOR_COUNT][3] = {
    {150, 250, 310}, {185, 290, 370}, {170, 280, 370},
    {180, 280, 340}, {200, 290, 350}};
constexpr uint16_t TOF_INVALID_DISTANCE_MM = 8191;
constexpr uint16_t TOF_TIMING_BUDGET_US = 20000;
constexpr uint16_t TOF_TIMEOUT_MS = 40;
constexpr uint16_t TOF_STEP_INTERVAL_MS = 25;

constexpr uint8_t LEFT_ENCODER_MUX_CHANNEL = 5;
constexpr uint8_t RIGHT_ENCODER_MUX_CHANNEL = 6;
constexpr uint8_t MPU6050_MUX_CHANNEL = 7;
constexpr uint8_t AS5600_ADDRESS = 0x36;
constexpr uint8_t MPU6050_ADDRESS = 0x68;
constexpr uint16_t AS5600_COUNTS_PER_REVOLUTION = 4096;
constexpr uint16_t DRIVE_MOTOR_RATED_RPM = 300;
constexpr float DRIVE_WHEEL_DIAMETER_MM = 43.0f;
constexpr float DRIVE_WHEEL_TRACK_MM = 145.0f;
constexpr float DRIVE_WHEEL_CIRCUMFERENCE_CM =
    DRIVE_WHEEL_DIAMETER_MM * PI / 10.0f;
// Page 3 map coordinates are measured in centimeters.
constexpr float MAP_UNITS_PER_WHEEL_REVOLUTION =
    DRIVE_WHEEL_CIRCUMFERENCE_CM;
// With X forward, Y left and Z up, MPU positive yaw is a left turn. Screen
// heading is clockwise-positive, so this sign keeps the map from mirroring.
constexpr int8_t MAP_YAW_DIRECTION = -1;

constexpr uint16_t LINE_CONTROL_INTERVAL_MS = 5;
constexpr uint16_t LINE_GAP_HOLD_MIN_MS = 25;
constexpr uint16_t LINE_GAP_HOLD_MAX_MS = 100;
constexpr float LINE_LOST_ERROR = 1.25f;
constexpr float LINE_CORNER_SPEED_REDUCTION = 0.40f;
// TX stores I as an integer; 5 on screen is Ki = 0.005 internally.
constexpr float LINE_INTEGRAL_GAIN_SCALE = 0.001f;
constexpr uint16_t LINE_MARKER_DEBOUNCE_MS = 20;
constexpr uint16_t LINE_MARKER_CLEAR_MS = 120;
constexpr uint16_t LINE_MINIMUM_LAP_MS = 500;
// Track test reported mirrored line correction. This affects IR steering only;
// do not apply it to ToF steering or change the proven motor pin/polarity map.
constexpr int8_t LINE_STEERING_DIRECTION = -1;

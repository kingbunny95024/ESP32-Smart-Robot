#pragma once
#include <stdint.h>

constexpr uint8_t SENSOR_TEST_SIGNATURE = 0xD9;
enum SensorTestPage : uint8_t { SENSOR_PAGE_IMU, SENSOR_PAGE_TOF, SENSOR_PAGE_WHEELS, SENSOR_PAGE_COUNT };
constexpr uint8_t SENSOR_IMU_FRESH = 1, SENSOR_IMU_CONFIG = 2, SENSOR_MAG_ID = 4;
// Only wire mode 9 uses these telemetry layouts; packet sizes are unchanged.
// IMU: XYZ accel milli-g in ghostX/Y/heading; XY gyro centideg/s in total/progress;
// lapTimeMs low16=Z gyro, high16=temperature deci-C; pitch=id, roll=I2C address.
// ToF: raw status bytes in pitch/roll/heading/X/Y; total=fresh mask,
// progress=range-valid mask; lapTimeMs=5 packed 3-bit MotionTof classifications.
// Wheels: lapTimeMs=left ticks, total/progress=low/high right ticks; lapState
// bits0/1=magnet-ready, bit2=fresh encoder pair. All pages keep motor output off.

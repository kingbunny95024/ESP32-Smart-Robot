#pragma once

#include <Arduino.h>

#include "Config.h"
#include "Packet.h"

struct SensorSnapshot {
  uint16_t distanceMm[TOF_SENSOR_COUNT];
  uint16_t tofRawMm[TOF_SENSOR_COUNT];
  uint8_t tofRangeStatus[TOF_SENSOR_COUNT];
  uint32_t tofSampleAt[TOF_SENSOR_COUNT];
  uint8_t tofValidMask;
  uint32_t imuSampleAt;
  uint32_t encoderSampleAt;
  uint8_t encoderReadyMask;
  int32_t leftEncoderTicks;
  int32_t rightEncoderTicks;
  float yawDegrees;
  float pitchDegrees;
  float rollDegrees;
  uint8_t lineBits;
  bool lineReady;
  bool tofReady;
  bool encodersReady;
  bool imuReady;
  // Additional raw diagnostics. Existing modes continue using their old fields.
  float gyroZRawDps;
  float imuTemperatureC;
  float accelerationG;
  float accelerationAxesG[3];
  float gyroAxesDps[3];
  uint8_t imuIdentity, imuAddress, magnetometerIdentity;
  bool imuConfigOk;
};

bool sensorsBegin();
void sensorsReadSnapshot(SensorSnapshot& snapshot);
void sensorsFillTelemetry(const SensorSnapshot& snapshot, RxPacket& telemetry);

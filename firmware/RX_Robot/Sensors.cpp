#include "Sensors.h"

#include <VL53L0X.h>
#include <Wire.h>
#include <math.h>

#include "Config.h"
#include "TofRange.h"
#include "ImuModel.h"

namespace {

constexpr uint8_t kAs5600StatusRegister = 0x0B;
constexpr uint8_t kAs5600RawAngleRegister = 0x0C;
constexpr uint8_t kAs5600MagnetDetected = 1 << 5;
constexpr uint8_t kMpuWhoAmIRegister = 0x75;
constexpr uint8_t kMpuPowerManagementRegister = 0x6B;
constexpr uint8_t kMpuConfigRegister = 0x1A;
constexpr uint8_t kMpuGyroConfigRegister = 0x1B;
constexpr uint8_t kMpuAccelConfigRegister = 0x1C;
constexpr uint8_t kMpuSensorDataRegister = 0x3B;
constexpr uint16_t kMpuCalibrationSamples = 300;
constexpr uint16_t kEncoderIntervalMs = 5;
constexpr uint16_t kImuIntervalMs = 5;

struct EncoderTracker {
  uint16_t previousRaw = 0;
  int32_t totalTicks = 0;
  bool seeded = false;
  bool ready = false;
};

portMUX_TYPE sensorMux = portMUX_INITIALIZER_UNLOCKED;
SensorSnapshot sharedSnapshot{};
TaskHandle_t sensorTaskHandle = nullptr;
VL53L0X tof[TOF_SENSOR_COUNT];
bool tofChannelReady[TOF_SENSOR_COUNT]{};
EncoderTracker leftEncoder;
EncoderTracker rightEncoder;
float gyroZBiasRaw = 0.0f;
float yawDegrees = 0.0f;
float pitchDegrees = 0.0f;
float rollDegrees = 0.0f;
uint32_t lastImuSampleUs = 0;
uint8_t imuAddress = MPU6050_ADDRESS, imuIdentity = 0;
struct MpuFrame { int16_t accel[3]{}, gyro[3]{}, temperature = 0; };

bool selectMuxChannel(uint8_t channel) {
  if (channel >= 8) {
    return false;
  }

  Wire.beginTransmission(TCA9548A_ADDRESS);
  Wire.write(static_cast<uint8_t>(1U << channel));
  return Wire.endTransmission() == 0;
}

bool readRegisters(uint8_t muxChannel, uint8_t address, uint8_t firstRegister,
                   uint8_t* output, uint8_t length) {
  if (output == nullptr || length == 0 || !selectMuxChannel(muxChannel)) {
    return false;
  }

  Wire.beginTransmission(address);
  Wire.write(firstRegister);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  const size_t received = Wire.requestFrom(static_cast<int>(address),
                                           static_cast<int>(length));
  if (received != length) {
    while (Wire.available()) {
      Wire.read();
    }
    return false;
  }

  for (uint8_t index = 0; index < length; ++index) {
    output[index] = static_cast<uint8_t>(Wire.read());
  }
  return true;
}

bool writeRegister(uint8_t muxChannel, uint8_t address, uint8_t reg, uint8_t value) {
  if (!selectMuxChannel(muxChannel)) {
    return false;
  }

  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

uint8_t readLineBits() {
  uint8_t bits = 0;
  for (uint8_t index = 0; index < LINE_SENSOR_COUNT; ++index) {
    if (digitalRead(PIN_LINE_SENSORS[index]) == LINE_SENSOR_REPORTED_LEVEL) {
      bits |= static_cast<uint8_t>(1U << index);
    }
  }
  return bits;
}

bool readAs5600(uint8_t muxChannel, uint16_t& rawAngle, bool& magnetDetected) {
  uint8_t status = 0;
  uint8_t angleBytes[2]{};
  const bool statusRead = readRegisters(muxChannel, AS5600_ADDRESS,
                                        kAs5600StatusRegister, &status, 1);
  const bool angleRead = readRegisters(muxChannel, AS5600_ADDRESS,
                                       kAs5600RawAngleRegister, angleBytes, 2);
  magnetDetected = statusRead && (status & kAs5600MagnetDetected) != 0;
  if (!angleRead) {
    return false;
  }

  rawAngle = static_cast<uint16_t>(((angleBytes[0] & 0x0F) << 8) | angleBytes[1]);
  return true;
}

void updateEncoder(EncoderTracker& tracker, uint16_t rawAngle, bool ready) {
  tracker.ready = ready;
  if (!ready) {
    tracker.seeded = false;
    return;
  }

  if (!tracker.seeded) {
    tracker.previousRaw = rawAngle;
    tracker.seeded = true;
    return;
  }

  int16_t delta = static_cast<int16_t>(rawAngle) -
                  static_cast<int16_t>(tracker.previousRaw);
  if (delta > static_cast<int16_t>(AS5600_COUNTS_PER_REVOLUTION / 2)) {
    delta -= AS5600_COUNTS_PER_REVOLUTION;
  } else if (delta < -static_cast<int16_t>(AS5600_COUNTS_PER_REVOLUTION / 2)) {
    delta += AS5600_COUNTS_PER_REVOLUTION;
  }

  tracker.totalTicks += delta;
  tracker.previousRaw = rawAngle;
}

void updateEncoders() {
  uint16_t leftRaw = 0;
  uint16_t rightRaw = 0;
  bool leftMagnet = false;
  bool rightMagnet = false;
  const bool leftRead = readAs5600(LEFT_ENCODER_MUX_CHANNEL, leftRaw, leftMagnet);
  const bool rightRead = readAs5600(RIGHT_ENCODER_MUX_CHANNEL, rightRaw, rightMagnet);

  updateEncoder(leftEncoder, leftRaw, leftRead && leftMagnet);
  updateEncoder(rightEncoder, rightRaw, rightRead && rightMagnet);

  portENTER_CRITICAL(&sensorMux);
  sharedSnapshot.leftEncoderTicks = leftEncoder.totalTicks;
  sharedSnapshot.rightEncoderTicks = rightEncoder.totalTicks;
  sharedSnapshot.encodersReady = leftEncoder.ready && rightEncoder.ready;
  sharedSnapshot.encoderReadyMask = (leftEncoder.ready ? 1U : 0U) |
                                    (rightEncoder.ready ? 2U : 0U);
  if (sharedSnapshot.encodersReady) sharedSnapshot.encoderSampleAt = millis();
  portEXIT_CRITICAL(&sensorMux);
}

bool readMpuFrame(MpuFrame& sample) {
  uint8_t frame[14]{};
  if (!readRegisters(MPU6050_MUX_CHANNEL, imuAddress,
                     kMpuSensorDataRegister, frame, sizeof(frame))) {
    return false;
  }

  for (uint8_t i = 0; i < 3; ++i) {
    sample.accel[i] = static_cast<int16_t>((frame[i * 2] << 8) | frame[i * 2 + 1]);
    sample.gyro[i] = static_cast<int16_t>((frame[8 + i * 2] << 8) | frame[9 + i * 2]);
  }
  sample.temperature = static_cast<int16_t>((frame[6] << 8) | frame[7]);
  return true;
}

bool identifyMpu() {
  imuIdentity = 0;
  for (uint8_t address = 0x68; address <= 0x69; ++address) {
    uint8_t identity = 0;
    if (!readRegisters(MPU6050_MUX_CHANNEL, address, kMpuWhoAmIRegister, &identity, 1)) continue;
    imuIdentity = identity; imuAddress = address;
    break;
  }
  portENTER_CRITICAL(&sensorMux);
  sharedSnapshot.imuIdentity = imuIdentity;
  sharedSnapshot.imuAddress = imuIdentity ? imuAddress : 0;
  sharedSnapshot.imuConfigOk = false; sharedSnapshot.magnetometerIdentity = 0;
  portEXIT_CRITICAL(&sensorMux);
  return ImuModel::supported(imuIdentity);
}

bool configureMpu() {
  const bool configured =
      writeRegister(MPU6050_MUX_CHANNEL, imuAddress,
                    kMpuPowerManagementRegister, 0x01) &&
      writeRegister(MPU6050_MUX_CHANNEL, imuAddress,
                    kMpuConfigRegister, 0x03) &&
      writeRegister(MPU6050_MUX_CHANNEL, imuAddress,
                    kMpuGyroConfigRegister, 0x00) &&
      writeRegister(MPU6050_MUX_CHANNEL, imuAddress,
                    kMpuAccelConfigRegister, 0x00);
  if (!configured) return false;
  if (ImuModel::hasAccelConfig2(imuIdentity) &&
      !writeRegister(MPU6050_MUX_CHANNEL, imuAddress, 0x1D, 0x03)) return false;
  uint8_t gyroConfig = 0xFF, accelConfig = 0xFF, filterConfig = 0xFF;
  if (!readRegisters(MPU6050_MUX_CHANNEL, imuAddress, kMpuGyroConfigRegister, &gyroConfig, 1) ||
      !readRegisters(MPU6050_MUX_CHANNEL, imuAddress, kMpuAccelConfigRegister, &accelConfig, 1) ||
      !readRegisters(MPU6050_MUX_CHANNEL, imuAddress, kMpuConfigRegister, &filterConfig, 1) ||
      gyroConfig != 0 || accelConfig != 0 || (filterConfig & 7) != 3) return false;
  if (ImuModel::hasAccelConfig2(imuIdentity)) {
    uint8_t accelFilter = 0;
    if (!readRegisters(MPU6050_MUX_CHANNEL, imuAddress, 0x1D, &accelFilter, 1) ||
        (accelFilter & 0x0F) != 3) return false;
  }
  portENTER_CRITICAL(&sensorMux); sharedSnapshot.imuConfigOk = true; portEXIT_CRITICAL(&sensorMux);
  return true;
}

void probeMagnetometer() {
  if (imuIdentity != ImuModel::mpu6500 && imuIdentity != ImuModel::mpu9250) return;
  // Probe for an AK8963 through bypass, without assuming that a 6500 board has
  // one. A missing compass does not prevent six-axis sampling or calibration.
  if (!writeRegister(MPU6050_MUX_CHANNEL, imuAddress, 0x6A, 0x00) ||
      !writeRegister(MPU6050_MUX_CHANNEL, imuAddress, 0x37, 0x02)) return;
  uint8_t identity = 0;
  if (!readRegisters(MPU6050_MUX_CHANNEL, 0x0C, 0x00, &identity, 1)) return;
  portENTER_CRITICAL(&sensorMux); sharedSnapshot.magnetometerIdentity = identity; portEXIT_CRITICAL(&sensorMux);
}

bool initializeMpu() {
  if (!identifyMpu() || !configureMpu()) return false;
  vTaskDelay(pdMS_TO_TICKS(50));
  probeMagnetometer();

  int64_t biasSum = 0;
  uint16_t validSamples = 0;
  for (uint16_t sample = 0; sample < kMpuCalibrationSamples; ++sample) {
    MpuFrame frame;
    if (readMpuFrame(frame)) {
      biasSum += frame.gyro[2];
      ++validSamples;
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }

  if (validSamples < kMpuCalibrationSamples * 3 / 4) {
    return false;
  }

  gyroZBiasRaw = static_cast<float>(biasSum) / validSamples;
  lastImuSampleUs = micros();
  return true;
}

void updateMpu(bool imuReady) {
  if (!imuReady) {
    return;
  }

  MpuFrame sample;
  if (!readMpuFrame(sample)) {
    return;
  }

  const uint32_t nowUs = micros();
  const float elapsedSeconds = (nowUs - lastImuSampleUs) * 0.000001f;
  lastImuSampleUs = nowUs;
  if (elapsedSeconds > 0.0f && elapsedSeconds < 0.1f) {
    yawDegrees += ((static_cast<float>(sample.gyro[2]) - gyroZBiasRaw) / 131.0f) *
                  elapsedSeconds;
    if (yawDegrees > 180.0f) {
      yawDegrees -= 360.0f;
    } else if (yawDegrees < -180.0f) {
      yawDegrees += 360.0f;
    }
  }

  const float ax = static_cast<float>(sample.accel[0]);
  const float ay = static_cast<float>(sample.accel[1]);
  const float az = static_cast<float>(sample.accel[2]);
  const float measuredPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
  const float measuredRoll = atan2f(ay, az) * RAD_TO_DEG;
  pitchDegrees += (measuredPitch - pitchDegrees) * 0.08f;
  rollDegrees += (measuredRoll - rollDegrees) * 0.08f;

  portENTER_CRITICAL(&sensorMux);
  sharedSnapshot.yawDegrees = yawDegrees;
  sharedSnapshot.pitchDegrees = pitchDegrees;
  sharedSnapshot.rollDegrees = rollDegrees;
  sharedSnapshot.imuSampleAt = millis();
  sharedSnapshot.gyroZRawDps = sample.gyro[2] / 131.0f;
  sharedSnapshot.imuTemperatureC = ImuModel::temperature(imuIdentity, sample.temperature);
  sharedSnapshot.accelerationG = sqrtf(ax * ax + ay * ay + az * az) / 16384.0f;
  for (uint8_t i = 0; i < 3; ++i) {
    sharedSnapshot.accelerationAxesG[i] = sample.accel[i] / 16384.0f;
    sharedSnapshot.gyroAxesDps[i] = sample.gyro[i] / 131.0f;
  }
  portEXIT_CRITICAL(&sensorMux);
}

void initializeTofSensors() {
  bool anyReady = false;
  for (uint8_t index = 0; index < TOF_SENSOR_COUNT; ++index) {
    const uint8_t channel = TOF_MUX_CHANNELS[index];
    VL53L0X& sensor = tof[index];
    sensor.setTimeout(TOF_TIMEOUT_MS);
    tofChannelReady[index] = selectMuxChannel(channel) && sensor.init() &&
                            sensor.setMeasurementTimingBudget(TOF_TIMING_BUDGET_US);
    if (tofChannelReady[index]) {
      // Each device retains its own initialization state. Continuous ranging
      // lets encoder/IMU polling run while the optical measurement is pending.
      sensor.startContinuous();
      tofChannelReady[index] = sensor.last_status == 0;
      anyReady = anyReady || tofChannelReady[index];
    }
  }

  portENTER_CRITICAL(&sensorMux);
  sharedSnapshot.tofReady = anyReady;
  portEXIT_CRITICAL(&sensorMux);
}

void invalidateTof(uint8_t index) {
  portENTER_CRITICAL(&sensorMux);
  sharedSnapshot.tofValidMask &= static_cast<uint8_t>(~(1U << index));
  sharedSnapshot.distanceMm[index] = SCR_INVALID_DISTANCE_MM;
  sharedSnapshot.tofRawMm[index] = SCR_INVALID_DISTANCE_MM;
  sharedSnapshot.tofRangeStatus[index] = 0xFF;
  portEXIT_CRITICAL(&sensorMux);
}

void updateOneTofSensor() {
  static constexpr uint8_t kPollSequence[] = {2, 0, 2, 1, 2, 3, 2, 4};
  static uint8_t sequenceIndex = 0;
  const uint8_t sensorIndex = kPollSequence[sequenceIndex];
  sequenceIndex = (sequenceIndex + 1) % (sizeof(kPollSequence) / sizeof(kPollSequence[0]));
  const uint8_t channel = TOF_MUX_CHANNELS[sensorIndex];
  uint8_t interruptStatus = 0;
  if (!tofChannelReady[sensorIndex] ||
      !readRegisters(channel, TOF_I2C_ADDRESS, VL53L0X::RESULT_INTERRUPT_STATUS,
                     &interruptStatus, 1)) {
    invalidateTof(sensorIndex);
    return;
  }

  // No wait loops: an unfinished sample cannot refresh its freshness stamp.
  if ((interruptStatus & 0x07) == 0) {
    if (millis() - sharedSnapshot.tofSampleAt[sensorIndex] > 350) invalidateTof(sensorIndex);
    return;
  }
  uint8_t result[12]{};
  if (!readRegisters(channel, TOF_I2C_ADDRESS, VL53L0X::RESULT_RANGE_STATUS,
                     result, sizeof(result)) ||
      !writeRegister(channel, TOF_I2C_ADDRESS, VL53L0X::SYSTEM_INTERRUPT_CLEAR, 1)) {
    invalidateTof(sensorIndex);
    return;
  }
  const uint16_t measuredMm = static_cast<uint16_t>((result[10] << 8) | result[11]);
  const uint16_t distanceMm = tofCorrectedRange(sensorIndex, measuredMm);
  const bool sampleValid = tofRangeValid(measuredMm) && tofRangeValid(distanceMm);
  portENTER_CRITICAL(&sensorMux);
  sharedSnapshot.distanceMm[sensorIndex] = distanceMm;
  sharedSnapshot.tofRawMm[sensorIndex] = measuredMm;
  sharedSnapshot.tofRangeStatus[sensorIndex] = (result[0] & 0x78) >> 3;
  sharedSnapshot.tofSampleAt[sensorIndex] = millis();
  if (sampleValid) sharedSnapshot.tofValidMask |= (1U << sensorIndex);
  else sharedSnapshot.tofValidMask &= static_cast<uint8_t>(~(1U << sensorIndex));
  portEXIT_CRITICAL(&sensorMux);
}

void sensorTask(void*) {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(5);

  digitalWrite(PIN_TCA_RESET, LOW);
  vTaskDelay(pdMS_TO_TICKS(10));
  digitalWrite(PIN_TCA_RESET, HIGH);
  vTaskDelay(pdMS_TO_TICKS(10));

  const bool imuReady = initializeMpu();
  portENTER_CRITICAL(&sensorMux);
  sharedSnapshot.imuReady = imuReady;
  portEXIT_CRITICAL(&sensorMux);

  updateEncoders();
  initializeTofSensors();

  uint32_t lastEncoderAt = 0;
  uint32_t lastMpuAt = 0;
  uint32_t lastTofAt = 0;
  for (;;) {
    const uint32_t now = millis();
    if (now - lastEncoderAt >= kEncoderIntervalMs) {
      updateEncoders();
      lastEncoderAt = now;
    }
    if (now - lastMpuAt >= kImuIntervalMs) {
      updateMpu(imuReady);
      lastMpuAt = now;
    }
    if (now - lastTofAt >= TOF_STEP_INTERVAL_MS) {
      updateOneTofSensor();
      lastTofAt = now;
    }
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

}  // namespace

bool sensorsBegin() {
  for (uint8_t index = 0; index < LINE_SENSOR_COUNT; ++index) {
    pinMode(PIN_LINE_SENSORS[index], INPUT);
  }
  pinMode(PIN_TCA_RESET, OUTPUT);
  digitalWrite(PIN_TCA_RESET, HIGH);

  portENTER_CRITICAL(&sensorMux);
  sharedSnapshot = SensorSnapshot{};
  for (uint8_t index = 0; index < TOF_SENSOR_COUNT; ++index) {
    sharedSnapshot.distanceMm[index] = SCR_INVALID_DISTANCE_MM;
    sharedSnapshot.tofRawMm[index] = SCR_INVALID_DISTANCE_MM;
    sharedSnapshot.tofRangeStatus[index] = 0xFF;
  }
  sharedSnapshot.lineReady = true;
  portEXIT_CRITICAL(&sensorMux);

  return xTaskCreatePinnedToCore(sensorTask, "rxSensors", 6144, nullptr, 1,
                                 &sensorTaskHandle, 0) == pdPASS;
}

void sensorsReadSnapshot(SensorSnapshot& snapshot) {
  portENTER_CRITICAL(&sensorMux);
  snapshot = sharedSnapshot;
  portEXIT_CRITICAL(&sensorMux);
  snapshot.lineBits = readLineBits();
}

void sensorsFillTelemetry(const SensorSnapshot& snapshot, RxPacket& telemetry) {
  for (uint8_t index = 0; index < TOF_SENSOR_COUNT; ++index) {
    telemetry.distanceMm[index] = snapshot.distanceMm[index];
  }
  telemetry.irBits = snapshot.lineBits;
  telemetry.headingDeg = static_cast<int16_t>(lroundf(snapshot.yawDegrees));
  telemetry.pitchDeg = static_cast<int8_t>(
      constrain(static_cast<int>(lroundf(snapshot.pitchDegrees)), -90, 90));
  telemetry.rollDeg = static_cast<int8_t>(
      constrain(static_cast<int>(lroundf(snapshot.rollDegrees)), -90, 90));

  if (snapshot.lineReady) {
    telemetry.flags |= RX_FLAG_IR_READY;
  }
  if (snapshot.tofReady) {
    telemetry.flags |= RX_FLAG_TOF_READY;
  }
  if (snapshot.encodersReady) {
    telemetry.flags |= RX_FLAG_ENCODERS_READY;
  }
  if (snapshot.imuReady) {
    telemetry.flags |= RX_FLAG_IMU_READY;
  }
}

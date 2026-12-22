#include "SettingsController.h"
#include "CalibrationStore.h"
#include "Proximity.h"

namespace {
bool imuFresh(const SensorSnapshot& s, uint32_t now) {
  return s.imuReady && s.imuConfigOk && ImuModel::supported(s.imuIdentity) &&
      s.imuSampleAt != 0 && now - s.imuSampleAt <= 60 && isfinite(s.gyroZRawDps) &&
      isfinite(s.imuTemperatureC) && isfinite(s.accelerationG);
}
int32_t ticks(int32_t a, int32_t b) { return static_cast<int32_t>(static_cast<uint32_t>(a) - static_cast<uint32_t>(b)); }
}
void SettingsController::stop(SettingsState state) { state_ = state; motion_.stop(); armed_ = false; }
void SettingsController::enter() {
  stop(SETTINGS_IDLE); lastCommand_ = SETTINGS_NONE; progress_ = 0;
  CalibrationStore::poll();
  if (CalibrationStore::status() == CalibrationStore::Status::Saving) state_ = SETTINGS_SAVING;
}
void SettingsController::exit() { stop(SETTINGS_CANCELLED); }
bool SettingsController::clear(const SensorSnapshot& s, uint32_t now) const {
  if (Proximity::near(s, 0x1F, 50, now)) return false;
  for (uint8_t i = 0; i < 5; ++i) {
    if (s.tofRangeStatus[i] == 0xFF || now - s.tofSampleAt[i] > 350 ||
        (!Proximity::fresh(s, i, now) && s.tofRawMm[i] != 8190 && s.tofRawMm[i] != 8191)) return false;
  }
  return true;
}
void SettingsController::save(const CalibrationData& data) {
  stop(CalibrationStore::save(data) ? SETTINGS_SAVING : SETTINGS_SAVE_ERROR);
}
void SettingsController::gyro(const SensorSnapshot& s, uint32_t now) {
  if (!imuFresh(s, now) || !motion_.fresh(s, now)) { stop(SETTINGS_SENSOR_FAULT); return; }
  if (state_ == SETTINGS_GYRO_SETTLING) {
    if (now - beganAt_ < 1500) return;
    encoderStart_[0] = s.leftEncoderTicks; encoderStart_[1] = s.rightEncoderTicks;
    beganAt_ = now; state_ = SETTINGS_GYRO_RUNNING;
  }
  // About 1 mm wheel travel; tolerate small AS5600 count jitter at rest.
  if (abs(ticks(s.leftEncoderTicks, encoderStart_[0])) > 32 ||
      abs(ticks(s.rightEncoderTicks, encoderStart_[1])) > 32) { stop(SETTINGS_WHEEL_MOVED); return; }
  if (s.accelerationG < 0.8f || s.accelerationG > 1.2f) { stop(SETTINGS_GRAVITY); return; }
  if (fabsf(s.gyroZRawDps) > 25) { stop(SETTINGS_GYRO_RANGE); return; }
  progress_ = constrain(static_cast<int>((now - beganAt_) / 40), 0, 100);
  if (s.imuSampleAt != lastSample_) {
    lastSample_ = s.imuSampleAt; ++samples_;
    const float delta = s.gyroZRawDps - mean_;
    mean_ += delta / samples_; varianceSum_ += delta * (s.gyroZRawDps - mean_);
    temperatureSum_ += s.imuTemperatureC;
  }
  if (now - beganAt_ < 4000) return;
  if (samples_ < 100) { stop(SETTINGS_TOO_FEW_SAMPLES); return; }
  if (varianceSum_ / (samples_ - 1) > 0.25f) { stop(SETTINGS_GYRO_NOISE); return; }
  CalibrationData data = CalibrationStore::current();
  data.flags = (data.flags & ~CAL_IMU_ID_MASK) | CAL_GYRO | (static_cast<uint32_t>(s.imuIdentity) << 16);
  data.gyroBiasDps = mean_; data.gyroTemperatureC = temperatureSum_ / samples_;
  save(data);
}
void SettingsController::update(const TxPacket& cmd, const SensorSnapshot& s, uint32_t now) {
  CalibrationStore::poll();
  imuIdentity_ = s.imuIdentity;
  temperature_ = imuFresh(s, now) ? static_cast<int16_t>(lroundf(s.imuTemperatureC * 10)) : -32768;
  rate_ = imuFresh(s, now) ? static_cast<int16_t>(constrain(lroundf(s.gyroZRawDps * 100), -32767L, 32767L)) : -32768;
  accelerationMilliG_ = imuFresh(s, now) ? static_cast<uint16_t>(constrain(lroundf(s.accelerationG * 1000), 0L, 65534L)) : 65535;
  if (cmd.touchAmpx10 != SETTINGS_SIGNATURE || cmd.buttons == SETTINGS_STOP) { stop(SETTINGS_CANCELLED); return; }
  if (abs(cmd.joyX) > 5 || abs(cmd.joyY) > 5) { stop(SETTINGS_CANCELLED); return; }
  if (cmd.buttons == SETTINGS_NONE) armed_ = true;
  const bool changed = cmd.buttons != lastCommand_; lastCommand_ = cmd.buttons;
  if (changed && armed_ && !settingsBusy(state_) && CalibrationStore::status() != CalibrationStore::Status::Saving) {
    if (cmd.buttons == SETTINGS_ENCODERS) {
      armed_ = false;
      if (!motion_.fresh(s, now)) { stop(SETTINGS_SENSOR_FAULT); return; }
      if (!clear(s, now)) { stop(SETTINGS_OBSTACLE); return; }
      motion_.startCalibration(s, now); state_ = SETTINGS_ENCODER_RUNNING;
    } else if (cmd.buttons == SETTINGS_GYRO) {
      armed_ = false; motion_.stop(); samples_ = 0; mean_ = varianceSum_ = temperatureSum_ = 0;
      encoderStart_[0] = s.leftEncoderTicks; encoderStart_[1] = s.rightEncoderTicks;
      beganAt_ = now; lastSample_ = 0; progress_ = 0; state_ = SETTINGS_GYRO_SETTLING;
    }
  }
  if (state_ == SETTINGS_ENCODER_RUNNING) {
    if (!clear(s, now)) { stop(SETTINGS_OBSTACLE); return; }
    const int result = motion_.calibrate(s, now);
    if (result < 0) stop(SETTINGS_SENSOR_FAULT);
    else if (result > 0) { CalibrationData data = CalibrationStore::current(); motion_.exportCalibration(data); save(data); }
  } else if (state_ == SETTINGS_GYRO_RUNNING || state_ == SETTINGS_GYRO_SETTLING) gyro(s, now);
  else if (state_ == SETTINGS_SAVING && CalibrationStore::status() != CalibrationStore::Status::Saving)
    stop(CalibrationStore::status() == CalibrationStore::Status::Saved ? SETTINGS_SAVED : SETTINGS_SAVE_ERROR);
}
void SettingsController::fillTelemetry(RxPacket& t) const {
  const CalibrationData& data = CalibrationStore::current();
  t.ghostState = state_; t.ghostTimeProgress = progress_;
  t.ghostTimeTotal = accelerationMilliG_;
  t.lapState = static_cast<uint8_t>(data.flags);
  if (!calibrationGyroMatches(data, imuIdentity_)) t.lapState &= static_cast<uint8_t>(~CAL_GYRO);
  t.ghostX = rate_; t.ghostY = temperature_;
  t.headingDeg = calibrationGyroMatches(data, imuIdentity_) ? static_cast<int16_t>(lroundf(data.gyroBiasDps * 100)) : 0;
}

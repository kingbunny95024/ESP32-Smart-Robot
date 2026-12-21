#pragma once
#include "Sensors.h"
#include "ShapePath.h"

class ShapeDrawingController {
 public:
  void enter();
  void exit();
  void update(const TxPacket& command, const SensorSnapshot& sensors, uint32_t now);
  bool manualDriveAllowed() const { return manualArmed_ && (state_ == SHAPE_MANUAL || state_ == SHAPE_STOPPED || state_ == SHAPE_DONE); }
  int leftOutput() const { return state_ == SHAPE_CALIBRATING ? calibrationOutput_[0] : output_[motorEncoder_[0]]; }
  int rightOutput() const { return state_ == SHAPE_CALIBRATING ? calibrationOutput_[1] : output_[motorEncoder_[1]]; }
  void fillTelemetry(RxPacket& telemetry) const;
 private:
  ShapePath path_;
  ShapePose pose_;
  ShapeState state_ = SHAPE_MANUAL;
  uint8_t lastCommand_ = SHAPE_CMD_NONE, shape_ = SHAPE_SQUARE, size_ = 60, speed_ = 100;
  uint8_t segment_ = 0;
  bool commandsArmed_ = false, manualArmed_ = false, calibrated_ = false;
  int8_t sign_[2] = {1, 1};
  uint8_t motorEncoder_[2] = {0, 1}, calibrationMotor_ = 0;
  int calibrationOutput_[2] = {0, 0};
  bool calibrationCoasting_ = false;
  uint32_t calibrationAt_ = 0;
  int output_[2] = {0, 0};
  int32_t previous_[2] = {0, 0}, calibrationStart_[2] = {0, 0};
  float travel_[2] = {0, 0}, velocity_[2] = {0, 0}, integral_[2] = {0, 0};
  float goalStart_[2] = {0, 0}, goalDelta_[2] = {0, 0}, lastMotion_[2] = {0, 0};
  uint32_t sampleAt_ = 0, updateAt_ = 0, runAt_ = 0, segmentAt_ = 0, settledAt_ = 0;
  uint32_t motionAt_[2] = {0, 0};
  uint32_t elapsed_ = 0;
  uint32_t runLimitMs_ = 0;
  bool tofPaused_ = false;
  uint8_t tofMissing_ = 0;
  uint32_t tofWaitAt_ = 0, tofGoodAt_ = 0, tofPauseTotal_ = 0;
  float progress_ = 0, completed_ = 0, rate_ = 0;
  void stop(ShapeState state);
  bool fresh(const SensorSnapshot& sensors, uint32_t now) const;
  void seed(const SensorSnapshot& sensors, uint32_t now);
  void handleCommand(const TxPacket& command, const SensorSnapshot& sensors, uint32_t now);
  void calibrate(const SensorSnapshot& sensors, uint32_t now);
  bool measure(const SensorSnapshot& sensors, uint32_t now);
  void beginSegment(uint32_t now);
  void follow(float dt, uint32_t now);
  int wheelOutput(uint8_t wheel, float targetSpeed, float error, float dt);
  bool proximitySafe(const SensorSnapshot& sensors, uint32_t now);
};

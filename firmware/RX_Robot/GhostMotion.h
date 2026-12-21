#pragma once
#include "Sensors.h"
#include "ShapePath.h"
#include "GhostRoute.h"
#include "CalibrationData.h"
#include "PlanarYaw.h"

class GhostMotion {
 public:
  bool calibrated() const { return calibrated_; }
  void loadCalibration(const CalibrationData& data);
  void exportCalibration(CalibrationData& data) const;
  bool fresh(const SensorSnapshot& s, uint32_t now) const;
  void seed(const SensorSnapshot& s, uint32_t now, bool clearPose);
  void stop();
  void startCalibration(const SensorSnapshot& s, uint32_t now);
  int calibrate(const SensorSnapshot& s, uint32_t now);
  bool measure(const SensorSnapshot& s, uint32_t now);
  void startStep(GhostStep step, bool newRun);
  int follow(float dt, uint8_t speed, uint32_t now, bool finalStep);
  float travel(uint8_t wheel) const { return pathTravel_[wheel]; }
  bool gyroAssisted() const { return yaw_.active(); }
  bool stationary() const { return fabsf(velocity_[0]) < 8 && fabsf(velocity_[1]) < 8; }
  const ShapePose& pose() const { return pose_; }
  void manual(int left, int right) { output_[0] = left; output_[1] = right; }
  int output(uint8_t wheel) const { return output_[wheel]; }
 private:
  bool calibrated_ = false, coasting_ = false;
  uint8_t motor_ = 0, map_[2] = {0, 1};
  int8_t sign_[2] = {1, 1};
  int32_t previous_[2]{}, calibrationStart_[2]{};
  int output_[2]{};
  float travel_[2]{}, velocity_[2]{}, integral_[2]{}, goal_[2]{}, delta_[2]{};
  float lastMotion_[2]{}, progress_ = 0, rate_ = 0, length_ = 0;
  uint32_t motionAt_[2]{}, sampleAt_ = 0, calibrationAt_ = 0, settledAt_ = 0;
  ShapePose pose_;
  CalibrationData calibration_;
  PlanarYaw yaw_;
  float pathTravel_[2]{};
};

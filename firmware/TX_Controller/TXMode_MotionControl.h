#pragma once
#include "TXMode.h"
#include "MotionTilt.h"
#include "RobotModel.h"

class TXMode_MotionControl : public TXMode {
 public:
  void init() override;
  void exit() override;
  void updateInput(const InputState& input,const RxPacket& telemetry,TxPacket& packet) override;
  void updateDisplay(Display& display,const RxPacket& telemetry) override;
 private:
  enum class State : uint8_t { WaitJoystick, JoystickStarting, Joystick, TiltWaiting, TiltStarting, Armed, Fault };
  State state_=State::WaitJoystick;
  RobotModel& model_=sharedRobotModel();
  TxImu::Snapshot imu_;
  MotionTilt tilt_;
  MotionTiltFilter filter_;
  Attitude::Quat viewYaw_,pose_;
  uint16_t token_=0;
  uint32_t okAt_=0,armingAt_=0,neutralAt_=0;
  bool pendingOk_=false,framePending_=false,viewSeeded_=false,online_=false;
  bool joystickNeutral_=true,centering_=false,seenOnline_=false;
  const char* faultText_="STOPPED";
  bool live(const RxPacket& telemetry) const;
  bool tiltSelected() const;
  bool canArm() const;
  void selectJoystick();
  void trip(const char* reason);
  void advance(const RxPacket& telemetry,uint32_t now);
  void handleOk(const InputState& input,uint32_t now);
  void command(const InputState& input,TxPacket& packet) const;
  const char* status() const;
  void overlay(TFT_eSprite& sprite);
};

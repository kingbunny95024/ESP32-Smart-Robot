#pragma once
#include "MotionControlProtocol.h"

class MotionControlController {
 public:
  void enter();
  void exit() { stop(MotionControl::State::Stopped); }
  void update(const TxPacket& command,uint32_t now);
  void fillTelemetry(RxPacket& telemetry) const;
  int leftCommand() const { return left_; }
  int rightCommand() const { return right_; }
 private:
  MotionControl::State state_=MotionControl::State::Stopped;
  uint16_t token_=0,seq_=0;
  uint32_t receivedAt_=0,neutralAt_=0;
  bool received_=false,centering_=false;
  int left_=0,right_=0;
  void stop(MotionControl::State state);
};

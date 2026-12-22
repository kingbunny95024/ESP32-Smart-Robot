#pragma once
#include "TXMode.h"
#include "HorizonProtocol.h"
#include "RobotModel.h"

class TXMode_Horizon : public TXMode {
 public:
  void init() override;
  void exit() override { pendingOk_=false; modelPending_=false; model_.cancel(); }
  void updateInput(const InputState& input,const RxPacket& telemetry,TxPacket& packet) override;
  void updateDisplay(Display& display,const RxPacket& telemetry) override;
 private:
  uint8_t page_=0,selected_=0,lastSide_=0,command_=0;
  bool pendingOk_=false,received_=false;
  uint32_t okAt_=0,sideAt_=0,stamp_=0,frameAt_=0,commandAt_=0;
  Attitude::Quat raw_,shown_,modelReference_;
  float phase_[2]{},targetPhase_[2]{},peak_=0;
  RobotModel& model_=sharedRobotModel();
  bool modelPending_=false,modelReady_=false;
  uint32_t modelPresentedAt_=0,modelCpuUs_=0;
  float modelFps_=0;
  RxPacket modelTelemetry_{};
  Attitude::Quat modelPose_;
  bool live(const RxPacket& telemetry) const;
  void changePage(int direction);
  void activate(const RxPacket& telemetry);
  void receive(const RxPacket& telemetry);
  void drawAttitude(TFT_eSprite& sprite,const RxPacket& telemetry,bool ready);
  void drawMotion(TFT_eSprite& sprite,const RxPacket& telemetry,bool ready);
  void drawModel(TFT_eSprite& sprite,const RxPacket& telemetry,bool ready);
  void drawModelOverlay(TFT_eSprite& sprite,const RxPacket& telemetry,bool ready);
  void drawHeader(TFT_eSprite& sprite,const RxPacket& telemetry,bool ready);
  void drawButtons(TFT_eSprite& sprite);
};

#pragma once
#include "HorizonProtocol.h"

// Deliberately short, experimental integration. Never used for motor control.
class ImuSpeedTrial {
 public:
  void reset() { state_=HORIZON_TRIAL_IDLE; speed_=0; }
  void start(bool ready,uint32_t now,float yaw) {
    state_=ready ? HORIZON_TRIAL_ZEROING : HORIZON_TRIAL_RETRY;
    at_=now; count_=0; zero_={}; velocity_={}; speed_=0;
    forward_={cosf(yaw),sinf(yaw),0};
  }
  void update(Attitude::Vec earthG,float dt,bool valid,bool still,bool straight,uint32_t now) {
    if (state_!=HORIZON_TRIAL_ZEROING && state_!=HORIZON_TRIAL_RUNNING) return;
    if (!valid || !isfinite(earthG.x) || !isfinite(earthG.y) || dt<=0 || dt>0.06f) {
      state_=HORIZON_TRIAL_WAIT; speed_=0; return;
    }
    if (state_==HORIZON_TRIAL_ZEROING) {
      if (!still) { state_=HORIZON_TRIAL_RETRY; return; }
      ++count_; zero_.x+=(earthG.x-zero_.x)/count_; zero_.y+=(earthG.y-zero_.y)/count_;
      if (now-at_>=600 && count_>=30) { state_=HORIZON_TRIAL_RUNNING; at_=now; }
      return;
    }
    if (!straight) { state_=HORIZON_TRIAL_RETRY; speed_=0; return; }
    if (now-at_>=3000) { state_=HORIZON_TRIAL_EXPIRED; speed_=0; return; }
    velocity_.x+=(earthG.x-zero_.x)*9.80665f*dt;
    velocity_.y+=(earthG.y-zero_.y)*9.80665f*dt;
    speed_=velocity_.x*forward_.x+velocity_.y*forward_.y;
    if (fabsf(speed_)>3) { state_=HORIZON_TRIAL_RETRY; speed_=0; }
  }
  uint8_t state() const { return state_; }
  float speed() const { return speed_; }
 private:
  uint8_t state_=HORIZON_TRIAL_IDLE;
  uint32_t at_=0;
  uint16_t count_=0;
  float speed_=0;
  Attitude::Vec zero_,velocity_,forward_;
};

#include "TXMode_MotionControl.h"
#include "Radio.h"
#include "Feedback.h"
#include <stdio.h>

namespace { constexpr uint16_t theme=0x66F6,accent=0xFD20; }
void TXMode_MotionControl::init() {
  selectJoystick(); framePending_=viewSeeded_=online_=seenOnline_=false;
  joystickNeutral_=true; okAt_=armingAt_=0; pose_=viewYaw_={}; imu_={}; tilt_={}; filter_.reset();
  model_.cancel(); TxImu::enable(true);
}
void TXMode_MotionControl::exit() {
  trip("STOPPED"); model_.cancel(); framePending_=false; TxImu::enable(false);
}
void TXMode_MotionControl::selectJoystick() {
  state_=State::WaitJoystick; pendingOk_=centering_=false; token_=0; filter_.reset();
}
void TXMode_MotionControl::trip(const char* reason) {
  if (state_!=State::Fault) faultText_=reason;
  state_=State::Fault; pendingOk_=centering_=false;
}
bool TXMode_MotionControl::tiltSelected() const {
  return state_==State::TiltWaiting || state_==State::TiltStarting || state_==State::Armed;
}
bool TXMode_MotionControl::live(const RxPacket& t) const {
  return radioIsLinkFresh(200) && t.linkOk && t.activeMode==MODE_MOTION_CONTROL && t.lapState==MotionControl::telemetry;
}
bool TXMode_MotionControl::canArm() const {
  return online_ && joystickNeutral_ && tilt_.healthy && !tilt_.disturbed &&
    fabsf(tilt_.pitch)<=8 && fabsf(tilt_.roll)<=8;
}
void TXMode_MotionControl::advance(const RxPacket& t,uint32_t now) {
  if (!online_) {
    if (seenOnline_) trip("STOP: LINK / MODE LOST");
    return;
  }
  seenOnline_=true;
  if (state_==State::Fault) return;
  if (tiltSelected() && !tilt_.healthy) { trip(MotionTilt::reason(tilt_.fault)); return; }
  const auto received=static_cast<MotionControl::State>(t.ghostState);
  if (state_==State::Joystick || state_==State::Armed) {
    const auto expected=state_==State::Joystick ? MotionControl::State::Joystick : MotionControl::State::Armed;
    if (received!=expected || t.ghostTimeTotal!=token_) trip("STOP: RECEIVER RESET");
    return;
  }
  if (state_==State::WaitJoystick) {
    if (!joystickNeutral_) { centering_=false; return; }
    if (!centering_) { centering_=true; neutralAt_=now; }
    if (now-neutralAt_>=MotionControl::neutralTimeMs && received==MotionControl::State::Ready) {
      state_=State::JoystickStarting; token_=t.ghostTimeTotal; armingAt_=now;
    }
    return;
  }
  if (state_==State::TiltWaiting) {
    if (!canArm()) { trip("STOP: CENTRE CONTROLS"); return; }
    if (now-armingAt_>2000) { trip("STOP: HANDOVER TIMEOUT"); return; }
    if (received==MotionControl::State::Ready) {
      state_=State::TiltStarting; token_=t.ghostTimeTotal; armingAt_=now;
    }
    return;
  }
  if (!joystickNeutral_ || (state_==State::TiltStarting && !canArm())) { trip("STOP: CENTRE CONTROLS"); return; }
  if (now-armingAt_>1000 || t.ghostTimeTotal!=token_ || received==MotionControl::State::Fault) {
    trip("STOP: HANDOVER FAILED"); return;
  }
  if (state_==State::JoystickStarting && received==MotionControl::State::Joystick) state_=State::Joystick;
  else if (state_==State::TiltStarting && received==MotionControl::State::Armed) {
    // Session-only neutral: arming slightly off-level must not launch the robot.
    filter_.setNeutral(tilt_.pitch,tilt_.roll);
    tilt_.throttle=tilt_.steer=0; tilt_.neutral=true; state_=State::Armed;
  }
}
void TXMode_MotionControl::handleOk(const InputState& input,uint32_t now) {
  if (input.navNewPress && input.nav==NAV_OK) {
    if (tiltSelected() || (state_==State::Fault && online_)) selectJoystick();
    else if (state_==State::Joystick && canArm()) { pendingOk_=true; okAt_=now; }
  }
  if (pendingOk_ && !canArm()) pendingOk_=false;
  // Only tilt arming waits for the existing double-OK exit window.
  if (pendingOk_ && now-okAt_>410) {
    pendingOk_=false; state_=State::TiltWaiting; armingAt_=now;
  }
}
void TXMode_MotionControl::command(const InputState& input,TxPacket& p) const {
  p.mode=MODE_MOTION_CONTROL; p.touchAmpx10=MotionControl::signature;
  p.buttons=tilt_.healthy ? MotionControl::imuValid : 0;
  p.joyX=p.joyY=0;
  if (state_==State::JoystickStarting || state_==State::Joystick) p.buttons|=MotionControl::joystick;
  if (state_==State::TiltStarting || state_==State::Armed) p.buttons|=MotionControl::arm;
  if (state_==State::Joystick || state_==State::WaitJoystick) {
    p.joyX=constrain(static_cast<int>(input.joyX),-100,100)*MotionControl::maxCommand/100;
    p.joyY=constrain(static_cast<int>(input.joyY),-100,100)*MotionControl::maxCommand/100;
  } else if (state_==State::Armed) { p.joyX=tilt_.steer; p.joyY=tilt_.throttle; }
  MotionControl::challenge(p,token_);
}
void TXMode_MotionControl::updateInput(const InputState& input,const RxPacket& t,TxPacket& p) {
  const uint32_t now=millis();
  imu_=TxImu::snapshot(); tilt_=filter_.update(imu_,now); online_=live(t);
  joystickNeutral_=input.joyX==0 && input.joyY==0;
  advance(t,now); handleOk(input,now); command(input,p);
  model_.step();
}
const char* TXMode_MotionControl::status() const {
  if (state_==State::Fault) return faultText_;
  if (!online_) return "ROBOT OFFLINE";
  if (state_==State::Joystick) return "JOYSTICK / TILT DISARMED";
  if (state_==State::WaitJoystick) return "CENTRE JOYSTICK";
  if (state_==State::JoystickStarting) return "JOYSTICK HANDOVER";
  if (state_==State::Armed) return tilt_.disturbed ? "TILT / BUMP FILTERING" : "TILT ARMED";
  return "ARMING TILT / HOLD NEUTRAL";
}
void TXMode_MotionControl::overlay(TFT_eSprite& s) {
  s.setTextDatum(TL_DATUM);
  s.fillRect(0,0,320,27,theme); s.setTextColor(TFT_BLACK,theme);
  s.drawString("MOTION CONTROL",9,5,2); s.drawRightString("TX IMU",311,8,1);
  s.fillRect(0,27,320,19,0x0841);
  s.setTextColor(state_==State::Armed ? TFT_GREEN : accent,0x0841); s.drawString(status(),9,32,1);
  const int cx=285,cy=108,r=25;
  s.fillCircle(cx,cy,r,0x1082); s.drawCircle(cx,cy,r,theme);
  s.drawCircle(cx,cy,15,0x2945); s.drawCircle(cx,cy,3,TFT_LIGHTGREY);
  s.drawLine(cx-r+4,cy,cx+r-4,cy,0x2945); s.drawLine(cx,cy-r+4,cx,cy+r-4,0x2945);
  if (imu_.attitudeReady) {
    float x=tilt_.roll/25,y=-tilt_.pitch/25;
    const float length=sqrtf(x*x+y*y); if (length>1) { x/=length; y/=length; }
    s.fillCircle(cx+lroundf(x*20),cy+lroundf(y*20),3,tilt_.healthy ? accent : TFT_DARKGREY);
  }
  s.fillRect(0,179,320,32,0x0841); char text[20];
  s.setTextColor(TFT_LIGHTGREY,0x0841);
  if (TxImu::fresh(imu_,millis()) && imu_.attitudeReady) snprintf(text,sizeof(text),"P %+.1f",tilt_.pitch);
  else snprintf(text,sizeof(text),"P --");
  s.drawString(text,9,187,2);
  if (TxImu::fresh(imu_,millis()) && imu_.attitudeReady) snprintf(text,sizeof(text),"R %+.1f",tilt_.roll);
  else snprintf(text,sizeof(text),"R --");
  s.drawString(text,102,187,2);
  const uint16_t color=tiltSelected() || state_==State::Fault ? TFT_RED : theme;
  s.fillRoundRect(214,182,98,26,4,color); s.setTextColor(TFT_BLACK,color);
  s.drawCentreString(state_==State::Fault ? "ACK STOP" : tiltSelected() ? "JOYSTICK" : "ARM TILT",263,187,2);
}
void TXMode_MotionControl::updateDisplay(Display& display,const RxPacket& t) {
  (void)t;
  auto& s=display.menuSprite;
  if (framePending_) {
    if (model_.busy()) return;
    overlay(s); display.presentContent(s); framePending_=false;
  }
  if (s.width()!=320 || s.height()<211) return;
  if (imu_.attitudeReady) {
    if (!viewSeeded_) {
      viewYaw_=Attitude::fromEuler(0,0,-Attitude::toEuler(imu_.orientation).yaw); viewSeeded_=true;
    }
    const auto relative=Attitude::multiply(viewYaw_,imu_.orientation);
    // The virtual robot and table remain fixed; the hand rotates the camera.
    pose_=Attitude::inverse(relative);
  }
  const float stationaryWheels[]={0,0};
  s.fillSprite(TFT_BLACK);
  model_.begin(s,pose_,stationaryWheels,0,false,true); framePending_=true;
}

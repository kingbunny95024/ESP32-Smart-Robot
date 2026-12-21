#include "MotionControlController.h"
#include "Config.h"

void MotionControlController::stop(MotionControl::State state) {
  if (state_!=state || state_==MotionControl::State::Armed || state_==MotionControl::State::Joystick) {
    if (++token_==0) ++token_;
  }
  state_=state; left_=right_=0; centering_=false;
}
void MotionControlController::enter() {
  stop(MotionControl::State::Stopped);
  if (++token_==0) ++token_;
  received_=centering_=false;
}
void MotionControlController::update(const TxPacket& p,uint32_t now) {
  using namespace MotionControl;
  if (received_ && now-receivedAt_>commandTimeoutMs) {
    stop(State::Fault); received_=false;
  }
  if (!valid(p)) { stop(State::Fault); return; }
  if (received_ && static_cast<int16_t>(p.seq-seq_)<=0) return;
  seq_=p.seq; receivedAt_=now; received_=true;
  if (!(p.buttons&(arm|joystick))) {
    if (state_==State::Armed || state_==State::Joystick || state_==State::Fault) stop(State::Stopped);
    left_=right_=0;
    if (!neutral(p)) { stop(State::Stopped); return; }
    if (!centering_) { centering_=true; neutralAt_=now; }
    if (now-neutralAt_>=neutralTimeMs) state_=State::Ready;
    return;
  }
  if (challenge(p)!=token_) { stop(State::Fault); return; }
  const State target=(p.buttons&joystick) ? State::Joystick : State::Armed;
  if (state_==State::Ready && neutral(p)) state_=target;
  if (state_!=target) { stop(State::Fault); return; }
  const int throttle=map(p.joyY,-100,100,-MOTOR_PWM_MAX,MOTOR_PWM_MAX);
  const int steering=RC_STEERING_DIRECTION*map(p.joyX,-100,100,-MOTOR_PWM_MAX,MOTOR_PWM_MAX);
  // Preserve RC motor polarity; limit the combined wheel command as well.
  const int limit=MOTOR_PWM_MAX*maxCommand/100;
  left_=constrain(throttle+steering,-limit,limit);
  right_=constrain(throttle-steering,-limit,limit);
}
void MotionControlController::fillTelemetry(RxPacket& t) const {
  t.lapState=MotionControl::telemetry; t.ghostState=static_cast<uint8_t>(state_);
  t.ghostTimeTotal=token_; t.ghostX=left_; t.ghostY=right_;
}

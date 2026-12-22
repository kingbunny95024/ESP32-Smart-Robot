#pragma once
#include "TxImu.h"
#include "MotionControlProtocol.h"

struct MotionTilt {
  enum class Fault : uint8_t { None, Calibration, Stale, Attitude, Acceleration, Impact, Gyro };
  float pitch=0,roll=0;
  bool healthy=false,neutral=false,disturbed=false;
  Fault fault=Fault::Attitude;
  int8_t throttle=0,steer=0;
  static int8_t command(float angle) {
    const float amount=fminf(1,fmaxf(0,(fabsf(angle)-3)/22));
    const float shaped=amount*(0.4f+0.6f*amount);
    return static_cast<int8_t>(lroundf(copysignf(shaped*MotionControl::maxCommand,angle)));
  }
  static MotionTilt read(const TxImu::Snapshot& s,uint32_t now) {
    MotionTilt t;
    const auto q=s.orientation;
    const float qNorm=q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z;
    if (!isfinite(qNorm) || qNorm<0.5f || qNorm>1.5f) return t;
    const auto e=Attitude::toEuler(s.orientation);
    t.pitch=e.pitch*180/Attitude::pi; t.roll=e.roll*180/Attitude::pi;
    t.fault=Fault::Stale;
    if (!s.sampleAt || now-s.sampleAt>80) return t;
    t.fault=Fault::Calibration;
    if (!s.gyroSaved || !s.levelSaved) return t;
    t.fault=Fault::Gyro;
    for (float g:s.gyro) if (!isfinite(g) || fabsf(g)>=240) return t;
    t.fault=Fault::Attitude;
    const bool state=s.state==TxImu::State::Ready || s.state==TxImu::State::Saved || s.state==TxImu::State::LevelSaved;
    if (!state || !s.attitudeReady || !isfinite(s.norm)) return t;
    for (float a:s.accel) if (!isfinite(a)) return t;
    t.fault=Fault::Impact;
    if (s.norm<0.25f || s.norm>2.5f) return t;
    for (float a:s.accel) if (fabsf(a)>=1.98f) return t; // Near the configured +/-2 g limit.
    t.fault=Fault::Acceleration;
    if (s.norm<0.72f || s.norm>1.28f) return t;
    t.fault=Fault::None; t.healthy=true;
    t.neutral=fabsf(t.pitch)<=3 && fabsf(t.roll)<=3;
    t.throttle=command(t.pitch); t.steer=command(t.roll);
    return t;
  }
  static const char* reason(Fault f) {
    switch (f) {
      case Fault::Calibration: return "STOP: TX CALIBRATION";
      case Fault::Stale: return "STOP: IMU DATA LOST";
      case Fault::Acceleration: return "STOP: PROLONGED SHAKE";
      case Fault::Impact: return "STOP: DROP / IMPACT";
      case Fault::Gyro: return "STOP: GYRO OVER-RANGE";
      default: return "STOP: IMU NOT READY";
    }
  }
};

// Keep arming through brief moderate bumps, but reduce drive toward zero.
// Hard faults are immediate; an episode needs 80 ms quiet to end, within 250 ms.
class MotionTiltFilter {
 public:
  void reset() { *this=MotionTiltFilter{}; }
  void setNeutral(float pitch,float roll) {
    reset(); neutralPitch_=pitch; neutralRoll_=roll;
  }
  MotionTilt update(const TxImu::Snapshot& s,uint32_t now) {
    MotionTilt t=MotionTilt::read(s,now);
    const uint32_t elapsed=seeded_ ? now-stamp_ : 0;
    stamp_=now; seeded_=true;
    if (!t.healthy && t.fault!=MotionTilt::Fault::Acceleration) {
      reset(); return t;
    }
    if (!t.healthy) {
      if (!disturbed_) { disturbed_=true; began_=now; }
      settling_=false;
    } else if (disturbed_) {
      if (!settling_) { settling_=true; quietAt_=now; }
      if (now-quietAt_>=80) disturbed_=false;
    }
    if (disturbed_ && now-began_>=250) {
      t.healthy=t.neutral=false; t.throttle=t.steer=0;
      t.fault=MotionTilt::Fault::Acceleration; reset(); return t;
    }
    mapControls(t,s.orientation);
    t.disturbed=disturbed_;
    if (disturbed_) {
      t.healthy=true; t.neutral=false; t.fault=MotionTilt::Fault::None;
      t.throttle=t.steer=0;
    }
    // No ramp on neutral or a fault; acceleration and direction changes are bounded.
    const float step=600.0f*(elapsed>50 ? 50 : elapsed)*0.001f;
    throttle_=t.neutral ? 0 : approach(throttle_,t.throttle,step);
    steer_=t.neutral ? 0 : approach(steer_,t.steer,step);
    t.throttle=static_cast<int8_t>(lroundf(throttle_));
    t.steer=static_cast<int8_t>(lroundf(steer_));
    return t;
  }
 private:
  static float bound(float angle) { return fmaxf(-25,fminf(25,angle)); }
  void mapControls(MotionTilt& t,const Attitude::Quat& orientation) {
    const auto up=Attitude::rotate(Attitude::inverse(Attitude::normalized(orientation)),{0,0,1});
    if (up.z>=0.5f) {
      limited_=false;
      drivePitch_=bound(t.pitch-neutralPitch_); driveRoll_=bound(t.roll-neutralRoll_);
    } else if (!limited_) {
      // Past 60 degrees, hold the capped direction until upright again. This
      // prevents Euler-axis flips at vertical/inverted poses from reversing drive.
      if (up.x*up.x+up.y*up.y>0.0001f) {
        const float z=fmaxf(0.001f,up.z);
        drivePitch_=bound(atan2f(-up.x,z)*180/Attitude::pi-neutralPitch_);
        driveRoll_=bound(atan2f(up.y,z)*180/Attitude::pi-neutralRoll_);
      }
      limited_=true;
    }
    t.neutral=!limited_ && fabsf(drivePitch_)<=3 && fabsf(driveRoll_)<=3;
    t.throttle=MotionTilt::command(drivePitch_); t.steer=MotionTilt::command(driveRoll_);
  }
  static float approach(float value,float target,float step) {
    return value+fmaxf(-step,fminf(step,target-value));
  }
  uint32_t stamp_=0,began_=0,quietAt_=0;
  float throttle_=0,steer_=0;
  float neutralPitch_=0,neutralRoll_=0,drivePitch_=0,driveRoll_=0;
  bool limited_=false;
  bool seeded_=false,disturbed_=false,settling_=false;
};

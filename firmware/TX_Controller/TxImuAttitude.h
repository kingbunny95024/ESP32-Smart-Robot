#pragma once
#include "AttitudeMath.h"
#include "TxImuCalibration.h"
extern "C" {
#include "src/Fusion/FusionAhrs.h"
}

// X points toward the controller's front. Gravity supplies the other axes,
// including an upside-down or inclined mounting, in the saved neutral pose.
class TxImuAttitude {
 public:
  void reset() { seeded_=false; stamp_=0; ready_=false; }
  static bool mounting(const float level[2],float basis[3][3]) {
    const float r=level[0]*Attitude::pi/180, p=level[1]*Attitude::pi/180;
    const float up[]={-sinf(p),sinf(r)*cosf(p),cosf(r)*cosf(p)};
    const float length=sqrtf(fmaxf(0,1-up[0]*up[0]));
    if (!isfinite(length) || length<0.25f) return false;
    for (int i=0;i<3;++i) {
      basis[0][i]=((i==0 ? 1.0f : 0.0f)-up[0]*up[i])/length;
      basis[2][i]=up[i];
    }
    basis[1][0]=up[1]*basis[0][2]-up[2]*basis[0][1];
    basis[1][1]=up[2]*basis[0][0]-up[0]*basis[0][2];
    basis[1][2]=up[0]*basis[0][1]-up[1]*basis[0][0];
    return true;
  }
  void update(uint32_t now,const float accel[3],const float gyro[3],const TxImuCalibrationData& cal) {
    float basis[3][3]={{1,0,0},{0,1,0},{0,0,1}};
    if ((cal.flags&2) && !mounting(cal.level,basis)) { reset(); return; }
    FusionVector a{},g{}; float norm=0;
    for (int i=0;i<3;++i) {
      if (!isfinite(accel[i]) || !isfinite(gyro[i]) || fabsf(gyro[i])>=240) { reset(); return; }
      norm+=accel[i]*accel[i];
      for (int j=0;j<3;++j) {
        a.array[i]+=basis[i][j]*accel[j];
        g.array[i]+=basis[i][j]*(gyro[j]-((cal.flags&1) ? cal.bias[j] : 0));
      }
    }
    const float dt=static_cast<uint32_t>(now-stamp_)*0.001f; stamp_=now;
    if (seeded_ && (dt<=0 || dt>0.08f)) { reset(); return; }
    if (!seeded_) {
      if (norm<0.85f*0.85f || norm>1.15f*1.15f) return;
      FusionAhrsInitialise(&filter_);
      auto settings=fusionAhrsDefaultSettings;
      settings.sampleRate=100; settings.gain=0.5f; settings.accelerationRejection=10;
      FusionAhrsSetSettings(&filter_,&settings);
      orientation_=Attitude::fromEuler(atan2f(a.axis.y,a.axis.z),
        atan2f(-a.axis.x,sqrtf(a.axis.y*a.axis.y+a.axis.z*a.axis.z)),0);
      FusionQuaternion q={{orientation_.w,orientation_.x,orientation_.y,orientation_.z}};
      FusionAhrsSetQuaternion(&filter_,q); FusionAhrsSkipStartup(&filter_);
      seeded_=true; ready_=false; started_=now; return;
    }
    if (norm<0.85f*0.85f || norm>1.15f*1.15f) a={};
    FusionAhrsSetSamplePeriod(&filter_,dt);
    FusionAhrsUpdateNoMagnetometer(&filter_,g,a);
    const auto q=FusionAhrsGetQuaternion(&filter_);
    orientation_=Attitude::normalized({q.element.w,q.element.x,q.element.y,q.element.z});
    ready_=now-started_>=500;
  }
  bool ready() const { return ready_; }
  Attitude::Quat orientation() const { return orientation_; }
 private:
  FusionAhrs filter_{};
  Attitude::Quat orientation_;
  uint32_t stamp_=0,started_=0;
  bool seeded_=false,ready_=false;
};

#include "HorizonController.h"
#include "CalibrationStore.h"
#include "MotionTof.h"

namespace {
constexpr float kMmPerTick = DRIVE_WHEEL_DIAMETER_MM * PI / AS5600_COUNTS_PER_REVOLUTION;
int16_t scaled(float value, float scale) {
  return isfinite(value) ? static_cast<int16_t>(constrain(lroundf(value*scale),-32767L,32767L)) : 0;
}
}
void HorizonController::enter() {
  armed_ = seeded_ = wheelSeeded_ = biasReady_ = false;
  flags_ = page_ = samples_ = 0; imuAt_ = wheelAt_ = stillAt_ = 0;
  rangeMask_=noEchoMask_=0;
  for (auto& mm:ranges_) mm=HORIZON_RANGE_UNKNOWN;
  speeds_[0] = speeds_[1] = gyroRate_ = wheelRate_ = 0;
  orientation_ = {}; yaw_.reset();
  trial_.reset(); trialArmed_=false;
  FusionAhrsInitialise(&filter_);
  FusionAhrsSettings settings = fusionAhrsDefaultSettings;
  settings.sampleRate = 200; settings.gain = 0.5f;
  settings.accelerationRejection = 10; settings.rejectionTimeout = 5;
  FusionAhrsSetSettings(&filter_, &settings);
}
void HorizonController::updateWheels(const SensorSnapshot& s, const CalibrationData& data, uint32_t now) {
  const bool calibrated = calibrationValid(data) && (data.flags & CAL_ENCODERS);
  if (calibrated) flags_ |= HORIZON_CALIBRATED;
  if (!calibrated || !s.encodersReady || now-s.encoderSampleAt > 160) {
    wheelSeeded_ = false; speeds_[0] = speeds_[1] = wheelRate_ = 0; return;
  }
  flags_ |= HORIZON_WHEELS;
  const int32_t raw[] = {s.leftEncoderTicks,s.rightEncoderTicks};
  for (uint8_t i=0;i<2;++i) {
    const uint8_t e = data.encoderForMotor[i];
    const int32_t phase = (raw[e] % 4096) * data.sign[e];
    phases_[i] = static_cast<uint16_t>((phase+4096)%4096);
  }
  if (!wheelSeeded_) {
    previous_[0]=raw[0]; previous_[1]=raw[1]; wheelAt_=s.encoderSampleAt; wheelSeeded_=true; return;
  }
  if (s.encoderSampleAt == wheelAt_) return;
  const float dt = (s.encoderSampleAt-wheelAt_)*0.001f;
  float distance[2]{};
  bool valid = dt>0 && dt<=0.16f;
  for (uint8_t i=0;i<2;++i) {
    const uint8_t e=data.encoderForMotor[i];
    distance[i]=static_cast<int32_t>(static_cast<uint32_t>(raw[e])-static_cast<uint32_t>(previous_[e]))*data.sign[e]*kMmPerTick;
    valid &= fabsf(distance[i]) <= 800*dt+2;
  }
  previous_[0]=raw[0]; previous_[1]=raw[1]; wheelAt_=s.encoderSampleAt;
  if (!valid) { flags_ &= ~HORIZON_WHEELS; wheelSeeded_=false; return; }
  for (uint8_t i=0;i<2;++i) speeds_[i] += dt/(0.08f+dt)*(distance[i]/dt-speeds_[i]);
  wheelRate_=(speeds_[1]-speeds_[0])/DRIVE_WHEEL_TRACK_MM*RAD_TO_DEG;
  yaw_.update((distance[1]-distance[0])/DRIVE_WHEEL_TRACK_MM,dt,s,data,now);
}
void HorizonController::learnBias(const SensorSnapshot& s, bool still, uint32_t now) {
  if (biasReady_) return;
  bool stable=still && s.accelerationG>0.9f && s.accelerationG<1.1f;
  for (uint8_t i=0;i<3;++i) {
    stable &= fabsf(s.gyroAxesDps[i])<5 && fabsf(s.accelerationAxesG[i]-lastAccel_[i])<0.025f;
    lastAccel_[i]=s.accelerationAxesG[i];
  }
  if (!stable) { stillAt_=0; samples_=0; return; }
  if (!stillAt_) { stillAt_=now; samples_=0; for (uint8_t i=0;i<3;++i) mean_[i]=variance_[i]=0; }
  ++samples_;
  for (uint8_t i=0;i<3;++i) {
    const float delta=s.gyroAxesDps[i]-mean_[i];
    mean_[i]+=delta/samples_; variance_[i]+=delta*(s.gyroAxesDps[i]-mean_[i]);
  }
  if (now-stillAt_<1500 || samples_<100) return;
  for (uint8_t i=0;i<3;++i) if (variance_[i]/samples_>0.08f) { stillAt_=0; return; }
  for (uint8_t i=0;i<3;++i) bias_[i]=mean_[i];
  biasReady_=true;
}
void HorizonController::updateAttitude(const SensorSnapshot& s, const CalibrationData& data, bool neutral, uint32_t now) {
  if (!s.imuReady || !s.imuConfigOk || now-s.imuSampleAt>60) { seeded_=false; return; }
  bool clipped=false;
  for (uint8_t i=0;i<3;++i) {
    if (!isfinite(s.gyroAxesDps[i]) || !isfinite(s.accelerationAxesG[i])) { seeded_=false; return; }
    clipped |= fabsf(s.gyroAxesDps[i])>=249;
  }
  if (clipped) { flags_|=HORIZON_CLIPPED; imuAt_=s.imuSampleAt; return; }
  flags_|=HORIZON_ATTITUDE;
  if (!biasReady_) flags_|=HORIZON_STILL;
  if (seeded_ && s.imuSampleAt==imuAt_) return;
  const float dt=(s.imuSampleAt-imuAt_)*0.001f; imuAt_=s.imuSampleAt;
  learnBias(s,neutral && (flags_&HORIZON_WHEELS) && fabsf(speeds_[0])<2 && fabsf(speeds_[1])<2,now);
  if (!seeded_) {
    const float ax=s.accelerationAxesG[0],ay=s.accelerationAxesG[1],az=s.accelerationAxesG[2];
    if (s.accelerationG<0.8f || s.accelerationG>1.2f) { flags_&=~HORIZON_ATTITUDE; return; }
    orientation_=Attitude::fromEuler(atan2f(ay,az),atan2f(-ax,sqrtf(ay*ay+az*az)),0);
    FusionQuaternion q={{orientation_.w,orientation_.x,orientation_.y,orientation_.z}};
    FusionAhrsSetQuaternion(&filter_,q); FusionAhrsSkipStartup(&filter_); seeded_=true; return;
  }
  if (dt<=0 || dt>0.06f) { seeded_=false; flags_&=~HORIZON_ATTITUDE; return; }
  FusionVector gyro{},accel{};
  for (uint8_t i=0;i<3;++i) {
    const float bias=biasReady_ ? bias_[i] : (i==2 && calibrationGyroMatches(data,s.imuIdentity) ? data.gyroBiasDps : 0);
    gyro.array[i]=s.gyroAxesDps[i]-bias;
    accel.array[i]=(s.accelerationG>0.8f && s.accelerationG<1.2f) ? s.accelerationAxesG[i] : 0;
  }
  FusionAhrsSetSamplePeriod(&filter_,dt);
  FusionAhrsUpdateNoMagnetometer(&filter_,gyro,accel);
  const FusionQuaternion q=FusionAhrsGetQuaternion(&filter_);
  orientation_={q.element.w,q.element.x,q.element.y,q.element.z};
  gyroRate_=gyro.axis.z*PlanarYaw::gyroToRoute;
  const FusionVector earth=FusionAhrsGetEarthAcceleration(&filter_);
  const bool still=neutral && (flags_&HORIZON_WHEELS) && fabsf(speeds_[0])<3 && fabsf(speeds_[1])<3;
  const auto angles=Attitude::toEuler(orientation_);
  const bool straight=fabsf(gyro.axis.z)<15 && fabsf(angles.roll)<0.18f && fabsf(angles.pitch)<0.18f;
  trial_.update({earth.axis.x,earth.axis.y,earth.axis.z},dt,s.accelerationG>0.8f && s.accelerationG<1.2f,
    still,straight,now);
}
void HorizonController::update(const TxPacket& cmd,const SensorSnapshot& s,uint32_t now) {
  flags_=0; page_=cmd.tuneD_GP<3 ? cmd.tuneD_GP : 0;
  rangeMask_=noEchoMask_=0;
  for (auto& mm:ranges_) mm=HORIZON_RANGE_UNKNOWN;
  if (cmd.touchAmpx10!=HORIZON_SIGNATURE) { armed_=false; return; }
  const bool neutral=abs(cmd.joyX)<=5 && abs(cmd.joyY)<=5;
  if (neutral) armed_=true;
  if (armed_) flags_|=HORIZON_ARMED;
  const CalibrationData& data=CalibrationStore::current();
  updateWheels(s,data,now); updateAttitude(s,data,neutral,now);
  if (page_==2) for (uint8_t i=0;i<5;++i) {
    const auto reading=MotionTof::classify(s,i,now);
    if (reading==MotionTof::Reading::Range) { ranges_[i]=s.distanceMm[i]; rangeMask_|=1U<<i; }
    else if (reading==MotionTof::Reading::TooClose) { ranges_[i]=0; rangeMask_|=1U<<i; }
    else if (reading==MotionTof::Reading::NoEcho) { ranges_[i]=8191; noEchoMask_|=1U<<i; }
  }
  if (cmd.buttons==0) trialArmed_=true;
  if (cmd.buttons==HORIZON_SPEED_TRIAL && trialArmed_ && page_==1) {
    trialArmed_=false;
    trial_.start(neutral && biasReady_ && (flags_&HORIZON_ATTITUDE) && (flags_&HORIZON_WHEELS) &&
      fabsf(speeds_[0])<3 && fabsf(speeds_[1])<3,now,Attitude::toEuler(orientation_).yaw);
  }
  if (!(flags_&HORIZON_ATTITUDE)) trial_.update({},0,false,false,false,now);
  if (yaw_.aligned()) flags_|=HORIZON_YAW_ALIGNED;
  acceleration_=isfinite(s.accelerationG) ? s.accelerationG : 0;
}
void HorizonController::fillTelemetry(RxPacket& t) const {
  const float q[]={orientation_.w,orientation_.x,orientation_.y,orientation_.z};
  for (uint8_t i=0;i<4;++i) t.distanceMm[i]=static_cast<uint16_t>(scaled(q[i],16384));
  t.distanceMm[4]=static_cast<uint16_t>(scaled(gyroRate_,10));
  t.ghostX=scaled(speeds_[0],1); t.ghostY=scaled(speeds_[1],1);
  t.headingDeg=scaled(wheelRate_,10);
  t.ghostTimeTotal=phases_[0]; t.ghostTimeProgress=phases_[1];
  t.ghostState=flags_; t.lapState=HORIZON_TELEMETRY|page_;
  t.lapTimeMs=static_cast<uint16_t>(scaled(acceleration_,1000)) |
    (static_cast<uint32_t>(static_cast<uint16_t>(scaled(trial_.speed(),1000)))<<16);
  t.pitchDeg=trial_.state(); t.rollDeg=0;
  // Only the model page replaces unused speed/rate fields. Quaternion,
  // wheel phases, IR and the original packet size remain unchanged.
  if (page_==2) {
    t.ghostState|=HORIZON_RANGES;
    t.distanceMm[4]=ranges_[0]; t.ghostX=horizonSigned(ranges_[1]);
    t.ghostY=horizonSigned(ranges_[2]); t.headingDeg=horizonSigned(ranges_[3]);
    t.lapTimeMs=static_cast<uint32_t>(ranges_[4]) | (static_cast<uint32_t>(rangeMask_)<<16) |
      (static_cast<uint32_t>(noEchoMask_)<<21);
  }
}

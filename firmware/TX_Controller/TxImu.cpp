#include "TxImu.h"
#include "TxImuCalibration.h"
#include "TxImuAttitude.h"
#include "Config.h"
#include <Wire.h>
#include <Preferences.h>
#include <atomic>

namespace {
enum class Phase : uint8_t { Off, Probe, Write, Wake, Verify, Sample, Fault };
constexpr uint8_t registers[]={0x6B,0x6C,0x1A,0x1B,0x1C,0x19,0x38};
constexpr uint8_t values[]={1,0,3,0,0,9,1};
portMUX_TYPE mux=portMUX_INITIALIZER_UNLOCKED;
TaskHandle_t worker=nullptr;
std::atomic<bool> enabled{false};
std::atomic<uint8_t> requested{0};
std::atomic<uint32_t> generation{0};
TxImu::Snapshot published,live;
TxImuCalibrationData calibration;
TxImuCalibrator calibrator;
TxImuAttitude attitude;
Phase phase=Phase::Off;
uint8_t regIndex=0;
uint32_t phaseAt=0;
uint32_t session=0;
bool active=false;

void publish() {
  live.gyroSaved=(calibration.flags&1)!=0; live.levelSaved=(calibration.flags&2)!=0;
  for (int i=0;i<3;++i) live.bias[i]=calibration.bias[i];
  for (int i=0;i<2;++i) live.level[i]=calibration.level[i];
  portENTER_CRITICAL(&mux); published=live; portEXIT_CRITICAL(&mux);
}
void load() {
  Preferences p; TxImuCalibrationData candidate;
  if (p.begin("tx-imu",true)) {
    if (p.getBytesLength("cal-v1")==sizeof(candidate) &&
        p.getBytes("cal-v1",&candidate,sizeof(candidate))==sizeof(candidate) && txImuCalibrationValid(candidate))
      calibration=candidate;
    p.end();
  }
}
bool save(TxImuCalibrationData candidate) {
  if (!enabled.load() || generation.load()!=session ||
      requested.load()==static_cast<uint8_t>(TxImu::Command::Cancel)) return false;
  candidate.checksum=txImuChecksum(candidate);
  if (!txImuCalibrationValid(candidate)) return false;
  Preferences p;
  if (!p.begin("tx-imu",false)) return false;
  TxImuCalibrationData checked;
  const bool ok=p.putBytes("cal-v1",&candidate,sizeof(candidate))==sizeof(candidate) &&
    p.getBytes("cal-v1",&checked,sizeof(checked))==sizeof(checked) &&
    txImuCalibrationValid(checked) && checked.checksum==candidate.checksum;
  p.end();
  if (ok) { calibration=candidate; attitude.reset(); live.attitudeReady=false; }
  return ok;
}
bool read(uint8_t reg,uint8_t* bytes,uint8_t count) {
  Wire.beginTransmission(live.address); Wire.write(reg);
  if (Wire.endTransmission(false)!=0) return false;
  if (Wire.requestFrom(static_cast<int>(live.address),static_cast<int>(count))!=count) return false;
  for (uint8_t i=0;i<count;++i) bytes[i]=Wire.read();
  return true;
}
bool write(uint8_t reg,uint8_t value) {
  Wire.beginTransmission(live.address); Wire.write(reg); Wire.write(value);
  return Wire.endTransmission()==0;
}
void fail(TxImu::State reason) {
  live.state=reason; live.sampleAt=0; live.attitudeReady=false; attitude.reset(); phase=Phase::Fault;
}
void restart() {
  live={}; live.address=0x68; live.state=TxImu::State::Starting;
  attitude.reset();
  regIndex=0; phase=Phase::Probe;
}
void configure(uint32_t now) {
  if (phase==Phase::Probe) {
    if (!read(0x75,&live.identity,1)) {
      if (live.address==0x68) ++live.address;
      else fail(TxImu::State::Missing);
    } else if (live.identity!=0x68) fail(TxImu::State::Unsupported);
    else phase=Phase::Write;
  } else if (phase==Phase::Write) {
    if (!write(registers[regIndex],values[regIndex])) { fail(TxImu::State::ConfigFault); return; }
    if (regIndex++==0) { phase=Phase::Wake; phaseAt=now; }
    else if (regIndex==sizeof(registers)) { regIndex=0; phase=Phase::Verify; }
  } else if (phase==Phase::Wake) {
    if (now-phaseAt>=50) phase=Phase::Write;
  } else if (phase==Phase::Verify) {
    uint8_t value=0xFF;
    if (!read(registers[regIndex],&value,1) || value!=values[regIndex]) { fail(TxImu::State::ConfigFault); return; }
    if (++regIndex==sizeof(registers)) { phase=Phase::Sample; phaseAt=now; live.state=TxImu::State::Ready; }
  }
}
void sample(uint32_t now) {
  uint8_t ready=0,bytes[14]{};
  if (!read(0x3A,&ready,1)) { fail(TxImu::State::Missing); return; }
  if (!(ready&1)) {
    if (now-(live.sampleAt ? live.sampleAt : phaseAt)>250) fail(TxImu::State::TooFewSamples);
    return;
  }
  if (!read(0x3B,bytes,sizeof(bytes))) { fail(TxImu::State::Missing); return; }
  // Arduino defines word(...) as a macro; do not use it as a decoder name.
  auto decodeSigned16=[&](uint8_t i) { return static_cast<int16_t>((static_cast<uint16_t>(bytes[i])<<8)|bytes[i+1]); };
  live.norm=0;
  for (int i=0;i<3;++i) {
    live.accel[i]=decodeSigned16(2*i)/16384.0f; live.gyro[i]=decodeSigned16(8+2*i)/131.0f;
    live.norm+=live.accel[i]*live.accel[i];
  }
  live.norm=sqrtf(live.norm); live.temperature=decodeSigned16(6)/340.0f+36.53f; live.sampleAt=now;
  live.roll=atan2f(live.accel[1],live.accel[2])*RAD_TO_DEG;
  live.pitch=atan2f(-live.accel[0],sqrtf(live.accel[1]*live.accel[1]+live.accel[2]*live.accel[2]))*RAD_TO_DEG;
  attitude.update(now,live.accel,live.gyro,calibration);
  live.orientation=attitude.orientation(); live.attitudeReady=attitude.ready();
  if (live.state!=TxImu::State::Calibrating) return;
  const auto result=calibrator.add(now,live.accel,live.gyro);
  live.progress=calibrator.progress(now);
  if (result==TxImuCalibrator::Busy) return;
  if (result==TxImuCalibrator::Done) {
    auto candidate=calibration; candidate.flags|=1; candidate.temperature=live.temperature;
    for (int i=0;i<3;++i) candidate.bias[i]=calibrator.bias(i);
    live.state=save(candidate) ? TxImu::State::Saved : TxImu::State::SaveError;
  } else live.state=result==TxImuCalibrator::AccelRange ? TxImu::State::AccelRange :
      result==TxImuCalibrator::TooFewSamples ? TxImu::State::TooFewSamples : TxImu::State::Motion;
}
void command(TxImu::Command cmd,uint32_t now) {
  if (cmd==TxImu::Command::None) return;
  if (cmd==TxImu::Command::Retry) {
    Wire.end(); active=false; phase=Phase::Off; live.state=TxImu::State::Starting;
    live.sampleAt=0; return;
  }
  if (cmd==TxImu::Command::Cancel) {
    if (live.state==TxImu::State::Calibrating) live.state=TxImu::State::Ready;
    return;
  }
  if (cmd==TxImu::Command::Clear) {
    const auto next=phase==Phase::Sample ? TxImu::State::Ready : live.state;
    live.state=save(TxImuCalibrationData{}) ? next : TxImu::State::SaveError; return;
  }
  if (phase!=Phase::Sample || !TxImu::fresh(live,now)) return;
  if (cmd==TxImu::Command::Calibrate) {
    calibrator.start(now); live.progress=0; live.state=TxImu::State::Calibrating;
  } else if (cmd==TxImu::Command::Level) {
    float rate=0; for (int i=0;i<3;++i) rate+=fabsf(live.gyro[i]-live.bias[i]);
    if (live.norm<0.85f || live.norm>1.15f) { live.state=TxImu::State::AccelRange; return; }
    if (rate>5) { live.state=TxImu::State::Motion; return; }
    auto candidate=calibration; candidate.flags|=2;
    candidate.level[0]=live.roll; candidate.level[1]=live.pitch;
    float basis[3][3];
    if (!TxImuAttitude::mounting(candidate.level,basis)) { live.state=TxImu::State::MountAngle; return; }
    live.state=save(candidate) ? TxImu::State::LevelSaved : TxImu::State::SaveError;
  }
}
void service(uint32_t now) {
  const bool wanted=enabled.load(std::memory_order_acquire);
  const uint32_t current=generation.load(std::memory_order_acquire);
  if (session!=current) {
    if (active) Wire.end();
    active=false; phase=Phase::Off; live.sampleAt=0; session=current;
  }
  if (!wanted) {
    if (active) { Wire.end(); active=false; phase=Phase::Off; live.state=TxImu::State::Off; live.sampleAt=0; }
    requested.store(0); publish(); return;
  }
  if (!active) {
    active=true; restart();
    if (!Wire.begin(PIN_TX_IMU_SDA,PIN_TX_IMU_SCL,100000)) fail(TxImu::State::ConfigFault);
    Wire.setTimeOut(3);
  }
  command(static_cast<TxImu::Command>(requested.exchange(0)),now);
  if (!active) { publish(); return; }
  if (phase==Phase::Sample) sample(now);
  else configure(now);
  publish();
}
void task(void*) {
  load();
  for (;;) { service(millis()); vTaskDelay(pdMS_TO_TICKS(active ? 10 : 50)); }
}
}
void TxImu::enable(bool value) {
  if (value && !worker && xTaskCreatePinnedToCore(task,"txImu",4096,nullptr,1,&worker,0)!=pdPASS) {
    portENTER_CRITICAL(&mux); published.state=State::TaskError; portEXIT_CRITICAL(&mux); return;
  }
  if (enabled.exchange(value,std::memory_order_acq_rel)!=value) {
    requested.store(0);
    generation.fetch_add(1,std::memory_order_release);
  }
}
bool TxImu::request(Command cmd) {
  if (!enabled.load(std::memory_order_acquire)) return false;
  if (cmd==Command::Cancel) { requested.store(static_cast<uint8_t>(cmd)); return true; }
  uint8_t empty=0;
  return requested.compare_exchange_strong(empty,static_cast<uint8_t>(cmd));
}
TxImu::Snapshot TxImu::snapshot() {
  portENTER_CRITICAL(&mux); const Snapshot s=published; portEXIT_CRITICAL(&mux); return s;
}
const char* TxImu::stateName(State state) {
  const char* names[]={"OFF","STARTING","NO MPU6050 / CHECK WIRING","UNSUPPORTED IMU","CONFIG FAILED",
    "LIVE / TX ONLY","STILL CALIBRATION","MOTION / NOISE: RETRY","ACCEL NOT NEAR 1 g","NO FRESH SAMPLES",
    "SAVE FAILED","GYRO SAVED","LEVEL SAVED","IMU TASK FAILED","X AXIS TOO VERTICAL"};
  const unsigned i=static_cast<unsigned>(state);
  return i<sizeof(names)/sizeof(names[0]) ? names[i] : "--";
}

#include "TXSettingsViews.h"
#include "NavSwitch.h"
#include <stdio.h>

namespace {
constexpr uint16_t kTheme=0xBDF7, kPanel=0x10A2;
const char* buttonName(NavButton button) {
  const char* names[]={"RELEASED","UP","DOWN","LEFT","RIGHT","OK"};
  return button<=NAV_OK ? names[button] : "--";
}
void header(TFT_eSprite& s, const char* page) {
  s.fillSprite(TFT_BLACK); s.setTextDatum(TL_DATUM);
  s.fillRect(0,0,320,27,kTheme); s.setTextColor(TFT_BLACK,kTheme);
  s.drawString("SETTINGS",9,5,2); s.drawRightString(page,311,5,2);
  s.setTextColor(TFT_CYAN,TFT_BLACK);
}
void button(TFT_eSprite& s, int x, int width, const char* label, bool selected) {
  s.fillRoundRect(x,184,width,25,3,kPanel);
  s.drawRoundRect(x,184,width,25,3,selected ? TFT_WHITE : TFT_DARKGREY);
  s.setTextColor(TFT_WHITE,kPanel); s.drawCentreString(label,x+width/2,189,2);
}
}
void SwitchDiagnostics::clearCounts() {
  for (auto& count:presses) count=0;
  last=NAV_NONE; low=4095; high=0;
}
void SwitchDiagnostics::update(const InputState& input) {
  raw=input.rawNav; held=input.nav;
  if (raw>NavSwitch::idleMin) released=true;
  else {
    if (released) { low=raw; high=raw; released=false; }
    low=min(low,raw); high=max(high,raw);
  }
  if (input.navNewPress && held>=NAV_UP && held<=NAV_OK) {
    last=held;
    if (presses[held-1]<99999) ++presses[held-1];
  }
}
void drawTxImuSettings(TFT_eSprite& s, const TxImu::Snapshot& imu,
                       uint8_t selected, uint8_t confirmation) {
  header(s,"TX IMU 2/3");
  const char* status=confirmation==1 ? "TX STILL: CONFIRM?" :
    confirmation==4 ? "CLEAR TX CALIBRATION?" : TxImu::stateName(imu.state);
  s.drawString(status,9,32,2);
  char text[64];
  snprintf(text,sizeof(text),"MPU6050  ID %02X  I2C %02X",imu.identity,imu.address);
  s.setTextColor(TFT_LIGHTGREY,TFT_BLACK); s.drawString(text,9,52,1);
  s.drawString("AXIS",9,65,1); s.drawString("ACCEL g",53,65,1);
  s.drawString("RAW d/s",138,65,1); s.drawString("BIAS d/s",233,65,1);
  const bool fresh=TxImu::fresh(imu,millis());
  for (uint8_t i=0;i<3;++i) {
    const int y=78+i*18;
    text[0]='X'+i; text[1]=0;
    s.setTextColor(TFT_CYAN,TFT_BLACK); s.drawString(text,9,y,2);
    s.setTextColor(TFT_WHITE,TFT_BLACK);
    if (fresh) snprintf(text,sizeof(text),"%+.3f",imu.accel[i]); else snprintf(text,sizeof(text),"--");
    s.drawRightString(text,116,y,2);
    if (fresh) snprintf(text,sizeof(text),"%+.2f",imu.gyro[i]); else snprintf(text,sizeof(text),"--");
    s.drawRightString(text,217,y,2);
    if (imu.gyroSaved) snprintf(text,sizeof(text),"%+.2f",imu.bias[i]); else snprintf(text,sizeof(text),"--");
    s.drawRightString(text,310,y,2);
  }
  s.setTextColor(TFT_LIGHTGREY,TFT_BLACK);
  if (fresh) snprintf(text,sizeof(text),"NORM %.3f g   CHIP %.1f C",imu.norm,imu.temperature);
  else snprintf(text,sizeof(text),"NORM --   CHIP --");
  s.drawString(text,9,136,1);
  const auto tilt=Attitude::toEuler(imu.orientation);
  if (fresh && imu.levelSaved && imu.attitudeReady)
    snprintf(text,sizeof(text),"TILT R %+.1f  P %+.1f",tilt.roll*RAD_TO_DEG,tilt.pitch*RAD_TO_DEG);
  else if (fresh) snprintf(text,sizeof(text),"TILT R %+.1f  P %+.1f",imu.roll,imu.pitch);
  else snprintf(text,sizeof(text),"TILT R --  P --");
  s.drawString(text,9,148,1);
  snprintf(text,sizeof(text),"GYRO %s   LEVEL %s",imu.gyroSaved ? "SAVED" : "NOT SET",imu.levelSaved ? "SAVED" : "NOT SET");
  s.drawString(text,9,160,1);
  s.fillRect(9,174,302,3,kPanel);
  if (imu.state==TxImu::State::Calibrating) s.fillRect(9,174,302*min(imu.progress,static_cast<uint8_t>(100))/100,3,TFT_CYAN);
  const char* labels[]={"GYRO","LEVEL","RETRY","CLEAR"};
  for (uint8_t i=0;i<4;++i) button(s,8+i*78,70,labels[i],selected==i);
}
void drawSwitchSettings(TFT_eSprite& s, const SwitchDiagnostics& input, bool testing) {
  header(s,"SWITCH 3/3");
  char text[64];
  snprintf(text,sizeof(text),"ADC %4d",input.raw); s.drawString(text,9,34,4);
  const char* decoded=input.raw>NavSwitch::idleMin ? "RELEASED" :
    NavSwitch::decode(input.raw)==NAV_NONE ? "OUT OF BAND" : buttonName(NavSwitch::decode(input.raw));
  s.setTextColor(TFT_WHITE,TFT_BLACK); s.drawRightString(decoded,311,40,2);
  snprintf(text,sizeof(text),"HELD %-8s LAST %s",buttonName(input.held),buttonName(input.last));
  s.drawString(text,9,69,1);
  if (input.low<=input.high) snprintf(text,sizeof(text),"PRESS RANGE %d .. %d",input.low,input.high);
  else snprintf(text,sizeof(text),"PRESS RANGE --");
  s.drawString(text,9,84,1);
  for (uint8_t i=0;i<5;++i) {
    const int x=8+i*62;
    s.setTextColor(TFT_LIGHTGREY,TFT_BLACK); s.drawString(buttonName(static_cast<NavButton>(i+1)),x,106,1);
    snprintf(text,sizeof(text),"%lu",static_cast<unsigned long>(input.presses[i]));
    s.setTextColor(TFT_CYAN,TFT_BLACK); s.drawString(text,x,120,2);
  }
  s.setTextColor(TFT_LIGHTGREY,TFT_BLACK);
  snprintf(text,sizeof(text),"OK %d..%d   IDLE >%d",NavSwitch::okMin,NavSwitch::okMax,NavSwitch::idleMin);
  s.drawString(text,9,148,1);
  snprintf(text,sizeof(text),"DEBOUNCE %u ms",NAV_DEBOUNCE_MS); s.drawString(text,9,163,1);
  button(s,8,304,testing ? "END TEST" : "TEST KEYS",true);
}

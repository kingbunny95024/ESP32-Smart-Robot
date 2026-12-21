#include "TXMode_Horizon.h"
#include "Radio.h"
#include "Feedback.h"
#include <stdio.h>

namespace {
constexpr uint16_t kTheme=0x4E7F,kPanel=0x18C3;
void number(TFT_eSprite& s,const char* label,float value,int x,int y,bool valid,int font=2) {
  char text[28];
  if (valid) snprintf(text,sizeof(text),"%s%+.2f",label,value);
  else snprintf(text,sizeof(text),"%s--",label);
  s.drawString(text,x,y,font);
}
void circleLine(TFT_eSprite& s,int x0,int y0,int x1,int y1,uint16_t color) {
  const int steps=max(abs(x1-x0),abs(y1-y0));
  for (int i=0;i<=steps;++i) {
    const int x=x0+(x1-x0)*i/max(1,steps),y=y0+(y1-y0)*i/max(1,steps);
    if ((x-160)*(x-160)+(y-108)*(y-108)<64*64) s.fillRect(x,y,1,1,color);
  }
}
}
void TXMode_Horizon::init() {
  model_.cancel(); modelPending_=false;
  modelPresentedAt_=modelCpuUs_=0; modelFps_=0;
  page_=selected_=lastSide_=command_=0; pendingOk_=received_=false;
  okAt_=sideAt_=stamp_=frameAt_=commandAt_=0; raw_=shown_=modelReference_={}; peak_=0;
  phase_[0]=phase_[1]=targetPhase_[0]=targetPhase_[1]=0;
}
bool TXMode_Horizon::live(const RxPacket& t) const {
  return radioIsLinkFresh(LINK_TIMEOUT_MS) && t.linkOk && t.activeMode==MODE_HORIZON && (t.lapState&0xFC)==HORIZON_TELEMETRY;
}
void TXMode_Horizon::changePage(int direction) {
  model_.cancel(); modelPending_=false;
  modelPresentedAt_=modelCpuUs_=0; modelFps_=0;
  page_=(page_+direction+3)%3; selected_=0; pendingOk_=false;
}
void TXMode_Horizon::activate(const RxPacket& t) {
  if (!live(t)) return;
  if (page_==0) { changePage(selected_==0 ? 1 : 2); return; }
  if (page_==1) {
    if (selected_==0) { command_=HORIZON_SPEED_TRIAL; commandAt_=millis(); }
    else peak_=0;
    return;
  }
  if (!(t.ghostState&HORIZON_ATTITUDE)) return;
  raw_=horizonQuaternion(t); shown_=raw_;
  modelReference_=Attitude::resetReference(raw_,modelReference_,selected_==0);
  model_.cancel(); modelPending_=false;
}
void TXMode_Horizon::receive(const RxPacket& t) {
  if (!live(t) || (received_ && stamp_==t.uptimeMs)) return;
  stamp_=t.uptimeMs;
  if (t.ghostState&HORIZON_ATTITUDE) raw_=horizonQuaternion(t);
  if (t.ghostState&HORIZON_WHEELS) {
    targetPhase_[0]=(t.ghostTimeTotal%4096)*(2*Attitude::pi/4096);
    targetPhase_[1]=(t.ghostTimeProgress%4096)*(2*Attitude::pi/4096);
    if (horizonHasMotion(t)) peak_=fmaxf(peak_,fabsf((static_cast<float>(t.ghostX)+t.ghostY)*0.0005f));
  }
  if (!received_) { shown_=raw_; phase_[0]=targetPhase_[0]; phase_[1]=targetPhase_[1]; }
  received_=true;
}
void TXMode_Horizon::updateInput(const InputState& input,const RxPacket& t,TxPacket& packet) {
  const uint32_t now=millis(); receive(t);
  if (command_ && now-commandAt_>=200) command_=0;
  if (input.navNewPress) {
    if (input.nav==NAV_OK) {
      if (pendingOk_ && now-okAt_<400) pendingOk_=false;
      else { pendingOk_=true; okAt_=now; }
    } else {
      pendingOk_=false;
      if (input.nav==NAV_UP || input.nav==NAV_DOWN) changePage(input.nav==NAV_UP ? 1 : -1);
      else if (input.nav==NAV_LEFT || input.nav==NAV_RIGHT) {
        if (lastSide_==input.nav && now-sideAt_<350) { changePage(input.nav==NAV_RIGHT ? 1 : -1); lastSide_=0; }
        else { selected_=1-selected_; lastSide_=input.nav; sideAt_=now; }
      }
    }
    feedbackPlay(HAPTIC_TICK);
  }
  if (pendingOk_ && now-okAt_>410) { pendingOk_=false; activate(t); feedbackPlay(HAPTIC_CLICK); }
  packet.mode=MODE_HORIZON; packet.touchAmpx10=HORIZON_SIGNATURE;
  packet.tuneD_GP=page_; packet.buttons=command_;
  packet.joyX=input.joyX; packet.joyY=input.joyY;
  if (page_==2) model_.step();
}
void TXMode_Horizon::drawAttitude(TFT_eSprite& s,const RxPacket& t,bool ready) {
  const bool attitude=ready && (t.ghostState&HORIZON_ATTITUDE);
  const auto e=Attitude::toEuler(shown_);
  const float pitch=-e.pitch*180/Attitude::pi,roll=e.roll;
  const float shift=constrain(pitch*1.5f,-110.0f,110.0f),cr=cosf(roll),sr=sinf(roll);
  for (int y=-64;y<=64;++y) {
    const int half=static_cast<int>(sqrtf(64*64-y*y));
    for (int x=-half;x<=half;++x) {
      const float vertical=x*sr+y*cr;
      const uint16_t sky=vertical<shift-30 ? 0x2395 : 0x345B;
      const uint16_t ground=vertical>shift+30 ? 0x3185 : 0x4A48;
      const uint16_t color=!attitude ? kPanel : fabsf(vertical-shift)<0.8f ? TFT_WHITE : vertical<shift ? sky : ground;
      s.fillRect(160+x,108+y,1,1,color);
    }
  }
  if (attitude) for (int mark=-60;mark<=60;mark+=5) {
    if (!mark) continue;
    const float v=shift+mark*1.5f; const int half=mark%10 ? 5 : mark%20 ? 12 : 23;
    circleLine(s,lroundf(160-half*cr+v*sr),lroundf(108+half*sr+v*cr),
      lroundf(160+half*cr+v*sr),lroundf(108-half*sr+v*cr),TFT_WHITE);
  }
  s.drawCircle(160,108,65,TFT_LIGHTGREY);
  s.drawCircle(160,108,66,0x4208);
  const int bankMarks[]={-60,-45,-30,-20,-10,0,10,20,30,45,60};
  for (int mark:bankMarks) {
    const float a=mark*Attitude::pi/180;
    const int inner=(mark%30==0) ? 54 : 59;
    s.drawLine(lroundf(160+sin(a)*inner),lroundf(108-cos(a)*inner),
      lroundf(160+sin(a)*63),lroundf(108-cos(a)*63),TFT_WHITE);
  }
  if (attitude) {
    const float a=-roll;
    s.fillTriangle(lroundf(160+sinf(a)*52),lroundf(108-cosf(a)*52),
      lroundf(160+sinf(a-0.065f)*59),lroundf(108-cosf(a-0.065f)*59),
      lroundf(160+sinf(a+0.065f)*59),lroundf(108-cosf(a+0.065f)*59),TFT_YELLOW);
  }
  s.drawLine(133,108,152,108,TFT_YELLOW); s.drawLine(168,108,187,108,TFT_YELLOW);
  s.drawLine(152,108,160,114,TFT_YELLOW); s.drawLine(160,114,168,108,TFT_YELLOW);
  s.fillTriangle(155,43,165,43,160,49,TFT_YELLOW);
  s.setTextColor(TFT_LIGHTGREY,TFT_BLACK);
  s.drawString("SPEED",7,59,1); s.drawString("PITCH",238,59,1);
  s.drawString("m/s",7,94,1); s.drawString("ROLL",238,109,1);
  s.setTextColor(TFT_WHITE,TFT_BLACK);
  number(s,"",(static_cast<float>(t.ghostX)+t.ghostY)*0.0005f,7,74,ready && horizonHasMotion(t) && (t.ghostState&HORIZON_WHEELS));
  number(s,"",pitch,238,74,attitude);
  number(s,"",e.roll*180/Attitude::pi,238,124,attitude);
  s.setTextColor(kTheme,TFT_BLACK); s.drawString("YAW",7,122,1);
  number(s,"",e.yaw*180/Attitude::pi,7,137,attitude);
  s.setTextColor(TFT_LIGHTGREY,TFT_BLACK); s.drawString("REL DEG",7,159,1);
  s.drawString("TURN d/s",238,151,1);
  number(s,"",horizonSigned(t.distanceMm[4])/10.0f,238,165,attitude && horizonHasMotion(t),1);
}
void TXMode_Horizon::drawMotion(TFT_eSprite& s,const RxPacket& t,bool ready) {
  const bool motion=ready && horizonHasMotion(t);
  const bool wheels=motion && (t.ghostState&HORIZON_WHEELS),imu=motion && (t.ghostState&HORIZON_ATTITUDE);
  s.setTextColor(kTheme,TFT_BLACK); s.drawString("LEFT WHEEL",9,50,1); s.drawString("RIGHT WHEEL",169,50,1);
  s.setTextColor(TFT_WHITE,TFT_BLACK);
  const float motorSpeed[]={t.ghostX/1000.0f,t.ghostY/1000.0f};
  const float values[]={motorSpeed[HORIZON_LEFT_MOTOR],motorSpeed[HORIZON_RIGHT_MOTOR]}; char text[40];
  for (uint8_t i=0;i<2;++i) {
    const int x=9+i*160;
    if (wheels) snprintf(text,sizeof(text),"%+.3f m/s",values[i]); else snprintf(text,sizeof(text),"-- m/s");
    s.drawString(text,x,63,2);
    if (wheels) snprintf(text,sizeof(text),"%+.2f km/h",values[i]*3.6f); else snprintf(text,sizeof(text),"-- km/h");
    s.drawString(text,x,82,2);
  }
  s.setTextColor(TFT_LIGHTGREY,TFT_BLACK);
  snprintf(text,sizeof(text),"PEAK %.2f m/s  %.2f km/h",peak_,peak_*3.6f); s.drawString(text,9,106,1);
  number(s,"ENC ",t.headingDeg/10.0f,9,123,wheels,1);
  number(s,"GYRO ",horizonSigned(t.distanceMm[4])/10.0f,169,123,imu,1);
  const float delta=(t.headingDeg-horizonSigned(t.distanceMm[4]))/10.0f;
  number(s,"TURN DIFF ",delta,9,138,wheels && imu,1); s.drawString("deg/s",249,138,1);
  const uint8_t state=static_cast<uint8_t>(t.pitchDeg);
  s.setTextColor(TFT_ORANGE,TFT_BLACK);
  if (motion && state==HORIZON_TRIAL_RUNNING) {
    const float speed=horizonSigned(t.lapTimeMs>>16)/1000.0f;
    snprintf(text,sizeof(text),"IMU EXP %.2f m/s  %.2f km/h",speed,speed*3.6f);
  } else snprintf(text,sizeof(text),"IMU EXP: %s",!motion ? "--" : horizonTrialName(state));
  s.drawString(text,9,155,1);
  s.setTextColor(TFT_DARKGREY,TFT_BLACK); s.drawString("WHEEL SPEED / SHORT IMU ESTIMATE",9,170,1);
}
void TXMode_Horizon::drawModel(TFT_eSprite& s,const RxPacket& t,bool ready) {
  const Attitude::Quat modelAttitude=Attitude::multiply(modelReference_,shown_);
  const float physicalPhase[]={phase_[HORIZON_LEFT_MOTOR],phase_[HORIZON_RIGHT_MOTOR]};
  model_.begin(s,modelAttitude,physicalPhase,t.irBits,ready && (t.flags&RX_FLAG_IR_READY));
  modelPending_=true; modelReady_=ready;
  modelTelemetry_=t; modelPose_=modelAttitude;
}
void TXMode_Horizon::drawModelOverlay(TFT_eSprite& s,const RxPacket& t,bool ready) {
  s.setTextDatum(TL_DATUM);
  const auto e=Attitude::toEuler(modelPose_);
  s.setTextColor(kTheme);
  const float angles[]={-e.pitch,e.roll,e.yaw}; const char* axes[]={"PITCH","ROLL","YAW"};
  for (uint8_t i=0;i<3;++i) {
    char value[10];
    if (ready && (t.ghostState&HORIZON_ATTITUDE)) snprintf(value,sizeof(value),"%+.0f",angles[i]*180/Attitude::pi);
    else snprintf(value,sizeof(value),"--");
    s.drawString(axes[i],7,54+i*33,1); s.drawString(value,7,67+i*33,1);
  }
  s.setTextColor(TFT_WHITE); s.drawString("ENC",277,60,1);
  s.drawString(ready && (t.ghostState&HORIZON_WHEELS) ? "LIVE" : "WAIT",277,74,1);
  s.drawString("FPS",277,100,1);
  char timing[16];
  if (modelFps_>0) snprintf(timing,sizeof(timing),"%.1f",modelFps_);
  else snprintf(timing,sizeof(timing),"--");
  s.drawString(timing,277,114,1);
  s.drawString("DRAW",7,154,1);
  if (modelCpuUs_) snprintf(timing,sizeof(timing),"%lums",static_cast<unsigned long>(min<uint32_t>(9999,modelCpuUs_/1000)));
  else snprintf(timing,sizeof(timing),"--");
  s.drawString(timing,7,166,1);
  s.drawString("IR",277,140,1);
  for (uint8_t i=0;i<5;++i) s.fillRect(277+i*6,154,4,4,
    !ready || !(t.flags&RX_FLAG_IR_READY) ? TFT_DARKGREY : t.irBits&(1U<<i) ? TFT_RED : 0x4000);
}
void TXMode_Horizon::updateDisplay(Display& display,const RxPacket& t) {
  receive(t); const bool ready=live(t); const uint32_t now=millis();
  const uint32_t elapsed=now-frameAt_;
  const float dt=frameAt_ ? (elapsed<100 ? elapsed : 100)*0.001f : 0.025f; frameAt_=now;
  if (ready && (t.ghostState&HORIZON_ATTITUDE)) shown_=Attitude::blend(shown_,raw_,dt/(0.02f+dt));
  if (ready && (t.ghostState&HORIZON_WHEELS)) for (uint8_t i=0;i<2;++i)
    phase_[i]=remainderf(phase_[i]+remainderf(targetPhase_[i]-phase_[i],2*Attitude::pi)*dt/(0.015f+dt),2*Attitude::pi);
  if (modelPending_) {
    if (ready!=modelReady_) { model_.cancel(); modelPending_=false; }
    else {
      if (model_.busy()) return;
      modelCpuUs_=model_.stats().cpuUs;
      drawHeader(display.menuSprite,modelTelemetry_,modelReady_);
      drawModelOverlay(display.menuSprite,modelTelemetry_,modelReady_);
      drawButtons(display.menuSprite);
      display.presentContent(display.menuSprite); modelPending_=false;
      const uint32_t presented=millis();
      if (modelPresentedAt_ && presented!=modelPresentedAt_) {
        const float fps=1000.0f/(presented-modelPresentedAt_);
        modelFps_=modelFps_>0 ? modelFps_+(fps-modelFps_)*0.25f : fps;
      }
      modelPresentedAt_=presented;
    }
  }
  TFT_eSprite& s=display.menuSprite; s.fillSprite(TFT_BLACK); s.setTextDatum(TL_DATUM);
  if (page_==2) { drawModel(s,t,ready); return; }
  drawHeader(s,t,ready);
  if (page_==0) drawAttitude(s,t,ready);
  else drawMotion(s,t,ready);
  drawButtons(s); display.presentContent(s);
}
void TXMode_Horizon::drawHeader(TFT_eSprite& s,const RxPacket& t,bool ready) {
  s.setTextDatum(TL_DATUM);
  s.fillRect(0,0,320,27,kTheme); s.setTextColor(TFT_BLACK,kTheme); s.drawString("HORIZON",9,5,2);
  const char* titles[]={"ATTITUDE 1/3","MOTION 2/3","MODEL 3/3"}; s.drawRightString(titles[page_],311,5,2);
  const char* status=!ready ? "OFFLINE / WAITING" : !(t.ghostState&HORIZON_ARMED) ? "CENTER JOYSTICK" :
    (t.ghostState&HORIZON_CLIPPED) ? "GYRO RANGE: ROTATE SLOWER" : !(t.ghostState&HORIZON_ATTITUDE) ? "IMU DATA WAIT" :
    (t.ghostState&HORIZON_STILL) ? "KEEP STILL: GYRO SETTLING" : "LIVE RC / RELATIVE YAW";
  if (page_==2) s.setTextColor(ready ? kTheme : TFT_ORANGE);
  else s.setTextColor(ready ? kTheme : TFT_ORANGE,TFT_BLACK);
  s.drawString(status,9,33,1);
}
void TXMode_Horizon::drawButtons(TFT_eSprite& s) {
  const char* labels[3][2]={{"MOTION","MODEL"},{"IMU TRIAL","RESET PEAK"},{"LEVEL XY","FRONT Z"}};
  for (uint8_t i=0;i<2;++i) {
    const int x=8+i*156; const uint16_t color=selected_==i ? kTheme : kPanel;
    s.fillRoundRect(x,182,148,24,4,color); s.drawRoundRect(x,182,148,24,4,selected_==i ? TFT_WHITE : TFT_DARKGREY);
    s.setTextDatum(MC_DATUM); s.setTextColor(selected_==i ? TFT_BLACK : TFT_WHITE,color); s.drawString(labels[page_][i],x+74,194,2);
  }
  s.setTextDatum(TL_DATUM);
}

#include "Display.h"
#include "Feedback.h"
#include "ShapeProtocol.h"
#include "LineObstacleProtocol.h"
#include "ObstacleAvoidProtocol.h"
#include "GhostProtocol.h"
#include "MotionControlProtocol.h"
#include <math.h>

#define MAX_PATH_POINTS 500
int16_t gpRawX[MAX_PATH_POINTS];
int16_t gpRawY[MAX_PATH_POINTS];
int gpCount = 0;
uint32_t lastGpAdd = 0;

extern TxPacket txPacket;

void Display::begin() {
  tft.init();
  tft.fillScreen(TFT_BLACK);
  tft.setRotation(TFT_SCREEN_ROTATION);
  tft.invertDisplay(false);

  // NO MORE ARROWS (->), we use dots (.) now!
  menuSprite.setColorDepth(8);
  if (!menuSprite.createSprite(320, 211)) Serial.println("DISPLAY ALLOCATION FAILED: menu 320x211");
  joySprite.setColorDepth(8);
  if (!joySprite.createSprite(136, 150)) Serial.println("DISPLAY ALLOCATION FAILED: joystick 136x150");
  radarSprite.setColorDepth(8);
  // RC reuses menuSprite for this panel; avoid a second 25.8 KB allocation.
  Serial.println("RC radar: shared menu framebuffer");
  statusSprite.setColorDepth(8);
  if (!statusSprite.createSprite(320, 29)) Serial.println("DISPLAY ALLOCATION FAILED: status 320x29");
  invalidateRegions();
}

void Display::forceMenuRedraw() { needsMenuDraw = true; }
void Display::forceFullRedraw() { firstDrawFull = true; }
void Display::notifyModeEntry() { freshModeEntry = true; gpCount = 0; }
void Display::fillThickLine(TFT_eSprite *spr, int x0, int y0, int x1, int y1, int wd, uint16_t color) {
  for(int w=0; w<wd; w++) spr->drawLine(x0+w, y0, x1+w, y1, color);
}

void Display::playStartupAnimation() {
  feedbackPlay(HAPTIC_STARTUP);
  int cx = 140, cy = 90; uint16_t orange = tft.color565(255, 80, 0);
  int bY = 140, tY = 40, tk = 8, gp = 6;
  menuSprite.fillSprite(TFT_BLACK); menuSprite.pushSprite(0, 0);
  for(int step=0; step<=(bY-tY); step+=6) {
    menuSprite.fillSprite(TFT_BLACK);
    for(int i=0; i<3; i++) menuSprite.fillRect(cx - 50 + (i*(tk+gp)), tY, tk, step, TFT_WHITE);
    menuSprite.pushSprite(0,0);
  }
  for(int step=0; step<=60; step+=5) {
    menuSprite.fillSprite(TFT_BLACK);
    for(int i=0; i<3; i++) menuSprite.fillRect(cx - 50 + (i*(tk+gp)), tY, tk, bY-tY, TFT_WHITE);
    for(int i=0; i<3; i++) fillThickLine(&menuSprite, cx - 10 + (i*(tk+gp)), cy, (cx - 10 + (i*(tk+gp))) + step, cy + step*1.1, tk, TFT_WHITE);
    menuSprite.pushSprite(0,0);
  }
  for(int step=0; step<=100; step+=5) {
    menuSprite.fillSprite(TFT_BLACK);
    for(int i=0; i<3; i++) menuSprite.fillRect(cx - 50 + (i*(tk+gp)), tY, tk, bY-tY, TFT_WHITE);
    for(int i=0; i<3; i++) fillThickLine(&menuSprite, cx - 10 + (i*(tk+gp)), cy, cx + 45 + (i*(tk+gp)), bY, tk, TFT_WHITE);
    for(int i=0; i<3; i++) fillThickLine(&menuSprite, cx - 40, bY + 10, cx + 40, tY - 10, (tk+gp)*3 + 12, TFT_BLACK);
    for(int i=0; i<3; i++) fillThickLine(&menuSprite, cx - 35 + (i*(tk+gp)), bY, (cx - 35 + (i*(tk+gp))) + step, bY - step*1.2, tk, orange);
    menuSprite.fillRect(0, 0, 320, tY, TFT_BLACK); menuSprite.fillRect(0, bY, 320, 240 - bY, TFT_BLACK);
    menuSprite.pushSprite(0,0);
  }
  menuSprite.setTextDatum(BL_DATUM); menuSprite.setTextColor(TFT_LIGHTGREY); menuSprite.drawString("ING'S", cx + 55, bY, 2); menuSprite.pushSprite(0,0);
  menuSprite.setTextDatum(TC_DATUM); menuSprite.setTextColor(TFT_WHITE); menuSprite.drawString("CREATION", 160, bY + 15, 4); menuSprite.pushSprite(0,0);
  menuSprite.setTextDatum(BR_DATUM); menuSprite.setTextColor(TFT_DARKGREY); menuSprite.drawString("Smart Robot", 310, 230, 2); menuSprite.pushSprite(0,0);
  tft.fillScreen(TFT_BLACK);
}

uint16_t Display::blendColor(uint16_t color, float amount) {
  uint8_t r = (color >> 11) & 0x1F; uint8_t g = (color >> 5) & 0x3F; uint8_t b = color & 0x1F;
  r = (uint8_t)(r * amount); g = (uint8_t)(g * amount); b = (uint8_t)(b * amount);
  return (r << 11) | (g << 5) | b;
}

void Display::playTransition(bool zoomIn, uint8_t mode) {
  uint16_t baseC = modeColor(mode);
  uint16_t c1 = blendColor(baseC, 0.2); uint16_t c2 = blendColor(baseC, 0.5); uint16_t c3 = blendColor(baseC, 0.8); uint16_t c4 = baseC;
  if(zoomIn) feedbackPlay(HAPTIC_ZOOM_IN); else feedbackPlay(HAPTIC_ZOOM_OUT);

  int frames = 20;
  for (int i = 0; i <= frames; i++) {
    float p = zoomIn ? ((float)i / frames) : (1.0f - ((float)i / frames));
    float ease = 1.0f - pow(1.0f - p, 4);
    menuSprite.fillSprite(TFT_BLACK);
    int currentR = ease * 340; float rotation = ease * 1.5;

    for (int ring = 4; ring >= 1; ring--) {
      uint16_t rColor = (ring==4)? c1 : (ring==3)? c2 : (ring==2)? c3 : c4;
      int rSize = currentR * (ring * 0.25);
      for(int angle = 0; angle < 360; angle += 60) {
        int x1 = 160 + cos(radians(angle) + rotation) * rSize; int y1 = 120 + sin(radians(angle) + rotation) * rSize;
        int x2 = 160 + cos(radians(angle + 60) + rotation) * rSize; int y2 = 120 + sin(radians(angle + 60) + rotation) * rSize;
        menuSprite.fillTriangle(160, 120, x1, y1, x2, y2, rColor); menuSprite.drawLine(x1, y1, x2, y2, TFT_BLACK);
      }
    }
    menuSprite.fillCircle(160, 120, currentR * 0.15, TFT_BLACK); menuSprite.pushSprite(0, 0);
  }
  tft.fillScreen(TFT_BLACK); firstDrawFull = true;
}

void Display::drawSystemStatus(const InputState &input, const RxPacket &telemetry,
                               bool radioReady, bool linkFresh, bool sendOk) {
  const bool linkOnline = radioReady && linkFresh && telemetry.linkOk != 0;
  TFT_eSprite& s = statusSprite;
  s.fillSprite(TFT_BLACK);
  s.setTextDatum(TL_DATUM);
  s.drawFastHLine(0, 0, SCREEN_WIDTH, TFT_DARKGREY);

  const uint16_t linkColor = linkOnline ? TFT_GREEN : TFT_RED;
  s.fillCircle(10, 14, 4, linkColor);
  s.setTextColor(linkColor, TFT_BLACK);
  s.drawString(linkOnline ? "LINK" : "OFFLINE", 18, 6, 2);

  s.setTextColor(sendOk ? TFT_CYAN : TFT_ORANGE, TFT_BLACK);
  s.drawString(sendOk ? "TX" : "TX?", 91, 6, 2);

  char batteryText[16];
  snprintf(batteryText, sizeof(batteryText), "%u%%", input.txBatteryPct);
  s.setTextColor(TFT_WHITE, TFT_BLACK);
  s.drawString("BAT", 132, 6, 2);
  s.drawString(batteryText, 169, 6, 2);

  const char* robotState = "SAFE";
  if (linkOnline && telemetry.activeMode == MODE_RC_CONTROL) {
    robotState = "DRIVE";
  } else if (linkOnline && telemetry.activeMode == MODE_LINE_FOLLOW) {
    const bool tracking = telemetry.ghostState == LINE_STATE_FOLLOWING ||
                          telemetry.ghostState == LINE_STATE_LAP_RUNNING ||
                          telemetry.ghostState == LINE_STATE_MAP_RUNNING;
    robotState = tracking ? "TRACK" : "MANUAL";
  } else if (linkOnline && telemetry.activeMode == MODE_LINE_OBSTACLE) {
    robotState = obstacleRunning(telemetry.ghostState) ? "TRACK" : "STOP";
  } else if (linkOnline && telemetry.activeMode == MODE_SHAPE_DRAWING) {
    robotState = shapeMoving(telemetry.ghostState) ? "SHAPE" : "STOP";
  } else if (linkOnline && telemetry.activeMode == MODE_OBSTACLE_AVOID) {
    robotState = avoidRunning(telemetry.ghostState) ? "ROAM" : "STOP";
  } else if (linkOnline && telemetry.activeMode == MODE_GHOST_PATH) {
    robotState = ghostMoving(telemetry.ghostState) ? "GHOST" : "STOP";
  } else if (linkOnline && telemetry.activeMode == MODE_HORIZON) {
    robotState = "MANUAL";
  } else if (linkOnline && telemetry.activeMode == MODE_MOTION_CONTROL) {
    if (telemetry.lapState == MotionControl::telemetry) {
      robotState = telemetry.ghostState == static_cast<uint8_t>(MotionControl::State::Armed) ? "ARMED" :
        telemetry.ghostState == static_cast<uint8_t>(MotionControl::State::Joystick) ? "MANUAL" : "STOP";
    }
  }
  s.setTextColor(linkOnline ? TFT_CYAN : TFT_DARKGREY, TFT_BLACK);
  s.drawRightString(robotState, 312, 6, 2);
  present(statusTiles_, s, 0, 211, 320, 29);
}

uint16_t Display::modeColor(uint8_t mode) {
  switch (mode) {
    case 1: return TFT_CYAN;     case 2: return TFT_GREEN;    case 3: return TFT_YELLOW;
    case 4: return TFT_ORANGE;   case 5: return TFT_MAGENTA;  case 6: return TFT_RED;
    case 8: return TFT_PURPLE;   case 9: return TFT_PINK;
    case 10: return TFT_DARKGREY; case 11: return TFT_CYAN;   case 12: return TFT_MAGENTA;
    case 13: return 0x4E7F;
    case MODE_MOTION_CONTROL: return 0x66F6;
    default: return TFT_WHITE;
  }
}

const char* Display::modeName(uint8_t mode) {
  switch (mode) {
    case 1: return "RC CONTROL";   case 2: return "LINE FOLLOW"; case 3: return "LINE + OBS";
    case 4: return "OBSTACLE AVOID";case 5: return "GHOST PATH"; case 6: return "HAND FOLLOW";
    case 8: return "SPEED TEST";  case 9: return "SENSOR TEST";
    case 10: return "SETTINGS";    case 11: return "TOUCH CTRL"; case 12: return "SHAPE DRAWING";
    case 13: return "HORIZON";
    case MODE_MOTION_CONTROL: return "MOTION CONTROL";
    default: return "UNKNOWN";
  }
}

uint16_t Display::distanceColor(uint16_t mm) {
  if (mm == SCR_INVALID_DISTANCE_MM || mm > 2000) return TFT_DARKGREY;
  if (mm <= 120) return TFT_RED; if (mm <= 300) return TFT_ORANGE; return TFT_YELLOW;
}

void Display::drawDottedRay(TFT_eSprite* spr, int x0, int y0, int x1, int y1, uint16_t color) {
  for (int i = 1; i <= 18; i += 2) spr->fillCircle(x0 + ((x1 - x0) * i) / 18, y0 + ((y1 - y0) * i) / 18, 2, color);
}

void Display::catmullRom(RadarPoint p0, RadarPoint p1, RadarPoint p2, RadarPoint p3, float t, RadarPoint &out) {
  float t2 = t * t; float t3 = t2 * t;
  out.x = 0.5f * ((2*p1.x) + (-p0.x+p2.x)*t + (2*p0.x-5*p1.x+4*p2.x-p3.x)*t2 + (-p0.x+3*p1.x-3*p2.x+p3.x)*t3);
  out.y = 0.5f * ((2*p1.y) + (-p0.y+p2.y)*t + (2*p0.y-5*p1.y+4*p2.y-p3.y)*t2 + (-p0.y+3*p1.y-3*p2.y+p3.y)*t3);
}

void Display::drawHeader(uint8_t mode) {
  uint16_t c = modeColor(mode);
  menuSprite.fillRect(0, 0, 320, 26, c);
  menuSprite.setTextColor(TFT_BLACK, c);
  menuSprite.drawString(modeName(mode), 10, 4, 4);
}

void Display::drawMenu(uint8_t targetMode) {
  float diff = targetMode - currentView;
  if (diff > 6.5) diff -= 13.0; if (diff < -6.5) diff += 13.0;
  currentView += diff * 0.25;
  if (currentView > 13.5) currentView -= 13.0; if (currentView < 0.5) currentView += 13.0;

  menuSprite.fillSprite(TFT_BLACK);
  menuSprite.fillRect(0, 0, 320, 24, TFT_DARKGREY);
  menuSprite.setTextColor(TFT_WHITE);
  menuSprite.drawString("SELECT DRIVING MODE", 65, 4, 2);

  for (int i = 1; i <= 13; i++) {
    float dist = i - currentView;
    if (dist > 6.5) dist -= 13.0; if (dist < -6.5) dist += 13.0;
    if (abs(dist) > 2.5) continue;

    int y = 130 + (dist * 50);
    float scale = 1.0 - (abs(dist) / 3.0);
    int w = 220 + (60 * scale); int h = 24 + (16 * scale);  int x = 160 - (w / 2);
    uint16_t color = modeColor(i);

    if (abs(dist) < 0.1) {
      menuSprite.fillRoundRect(x, y - h/2, w, h, 8, color);
      menuSprite.drawRoundRect(x+2, y - (h/2)+2, w-4, h-4, 6, TFT_WHITE);
      menuSprite.setTextColor(TFT_BLACK); menuSprite.setTextDatum(MC_DATUM);
      menuSprite.drawString(modeName(i), 160, y, 4); menuSprite.setTextDatum(TL_DATUM);
    } else {
      menuSprite.drawRoundRect(x, y - h/2, w, h, 6, TFT_DARKGREY);
      menuSprite.setTextColor(color); menuSprite.setTextDatum(MC_DATUM);
      menuSprite.drawString(modeName(i), 160, y, 2); menuSprite.setTextDatum(TL_DATUM);
    }
  }
  menuSprite.pushSprite(0, 0);
}

void Display::update(const InputState &input, const RxPacket &telemetry, bool linkFresh, bool sendOk, bool &inMenu, uint8_t targetMode, uint8_t activePage, uint8_t activeBtn) {
  if (inMenu) { drawMenu(targetMode); return; }

  if (firstDrawFull) {
    if (targetMode == 1) {
      tft.fillRect(0, 0, 320, 26, modeColor(targetMode));
      tft.setTextColor(TFT_BLACK, modeColor(targetMode));
      tft.drawString(modeName(targetMode), 10, 4, 4);
      tft.drawRoundRect(6, 30, 140, 154, 6, TFT_DARKGREY); tft.drawRoundRect(152, 30, 162, 154, 6, TFT_DARKGREY);
    }
    firstDrawFull = false;
  }

  // Routing
  if (targetMode == 1) drawModeRC(input, telemetry);
  else if (targetMode == 2 || targetMode == 3) {
    if (activePage == 0) drawPIDPage(targetMode, activeBtn, txPacket, telemetry);
    else if (activePage == 1) drawModeLapTimer(targetMode, activeBtn, telemetry);
    else if (activePage == 2) drawModeMapTrace(targetMode, telemetry);
  }
  else if (targetMode == 4) drawModeObstacleMap(targetMode, telemetry);
  else if (targetMode == 5) {
    if (activePage == 0) drawModeGhost(targetMode, activeBtn, telemetry);
    else drawPIDPage(targetMode, activeBtn, txPacket, telemetry);
  }
  else if (targetMode == 6) drawModeFollow(targetMode, telemetry);
  else if (targetMode == 11) drawModeTouch(targetMode, txPacket.touchAmpx10, telemetry);
  else if (targetMode == 12) drawModeShape(targetMode, activeBtn, txPacket.shapeSizeCm, telemetry);
  else if (targetMode == 13) drawModeHorizon(telemetry);
  else {
    menuSprite.fillSprite(TFT_BLACK); drawHeader(targetMode);
    menuSprite.setTextColor(TFT_WHITE); menuSprite.drawCentreString("UNDER CONSTRUCTION", 160, 100, 2);
    menuSprite.pushSprite(0, 0);
  }

  // Draw Top Right Pagination Dots (only for modes with pages)
  if (targetMode == 2 || targetMode == 3) {
    tft.fillCircle(280, 13, 4, (activePage == 0) ? TFT_WHITE : TFT_DARKGREY);
    tft.fillCircle(295, 13, 4, (activePage == 1) ? TFT_WHITE : TFT_DARKGREY);
    tft.fillCircle(310, 13, 4, (activePage == 2) ? TFT_WHITE : TFT_DARKGREY);
  } else if (targetMode == 5) {
    tft.fillCircle(295, 13, 4, (activePage == 0) ? TFT_WHITE : TFT_DARKGREY);
    tft.fillCircle(310, 13, 4, (activePage == 1) ? TFT_WHITE : TFT_DARKGREY);
  }

  // Draw Battery Bar at Bottom
  if (lastSendOk != sendOk || lastInput.txBatteryPct != input.txBatteryPct || lastTelemetry.rxBatteryMv != telemetry.rxBatteryMv) {
    tft.fillRect(0, 207, 320, 33, TFT_BLACK);
    tft.setTextColor(sendOk ? TFT_CYAN : TFT_ORANGE, TFT_BLACK);
    tft.drawString(sendOk ? "TX ok" : "TX wait", 8, 213, 2);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString("BAT", 72, 213, 2); tft.drawNumber(input.txBatteryPct, 106, 213, 2); tft.drawString("%", 132, 213, 2);
    char batBuf[16]; snprintf(batBuf, sizeof(batBuf), "%dmV", telemetry.rxBatteryMv);
    tft.drawRightString(batBuf, 312, 213, 2);
    lastSendOk = sendOk; lastInput = input; lastTelemetry = telemetry;
  }
}

// -----------------------------------------------------
// MODE 1: RC CONTROL
// -----------------------------------------------------
void Display::drawModeRC(const InputState &input, const RxPacket &telemetry) {
  TFT_eSprite& radar = rcRadarSurface();
  joySprite.fillSprite(TFT_BLACK);
  const int cx = 68; const int cy = 65; const int r = 50;
  joySprite.drawCircle(cx, cy, r, TFT_CYAN); joySprite.drawFastHLine(cx - r, cy, r * 2, TFT_CYAN); joySprite.drawFastVLine(cx, cy - r, r * 2, TFT_CYAN);
  int dotX = cx + map(input.joyX, -100, 100, -r, r); int dotY = cy - map(input.joyY, -100, 100, -r, r);
  joySprite.fillCircle(dotX, dotY, 6, TFT_CYAN);
  joySprite.setTextColor(TFT_WHITE);
  joySprite.drawString("X", 8, 130, 2); joySprite.drawNumber(input.joyX, 22, 130, 2);
  joySprite.drawString("Y", 80, 130, 2); joySprite.drawNumber(input.joyY, 94, 130, 2);
  joySprite.pushSprite(8, 32);

  radar.fillSprite(TFT_BLACK);
  int originX = 81; int originY = 110;
  radar.fillRoundRect(originX - 25, originY - 10, 50, 20, 10, TFT_DARKGREY);

  const int maxLen = 80; const int angles[5] = {-90, -45, 0, 45, 90};
  RadarPoint pts[5]; int highestAlert = 0;

  for (uint8_t i = 0; i < 5; i++) {
    uint16_t mm = telemetry.distanceMm[i]; uint16_t color = TFT_DARKGREY;
    if (mm != SCR_INVALID_DISTANCE_MM && mm < 2000) {
      color = distanceColor(mm);
      if (mm <= 120) highestAlert = 2; // RED
      else if (mm <= 300 && highestAlert < 1) highestAlert = 1; // ORANGE
    }
    int len = (mm == SCR_INVALID_DISTANCE_MM || mm > 2000) ? maxLen : constrain(map(mm, 0, 800, 10, maxLen), 10, maxLen);
    float a = radians(static_cast<float>(angles[i]));
    pts[i].x = originX + static_cast<int>(sin(a) * len); pts[i].y = originY - static_cast<int>(cos(a) * len);
    drawDottedRay(&radar, originX, originY, pts[i].x, pts[i].y, color);
    radar.fillCircle(pts[i].x, pts[i].y, 3, color);
  }

  RadarPoint prevInterp = pts[0];
  for (int seg = 0; seg < 4; seg++) {
    RadarPoint p0 = (seg == 0) ? pts[0] : pts[seg - 1]; RadarPoint p1 = pts[seg]; RadarPoint p2 = pts[seg + 1]; RadarPoint p3 = (seg == 3) ? pts[4] : pts[seg + 2];
    for (int step = 1; step <= 8; step++) {
      RadarPoint interp; catmullRom(p0, p1, p2, p3, (float)step / 8.0f, interp);
      radar.drawLine(prevInterp.x, prevInterp.y, interp.x, interp.y, TFT_WHITE); prevInterp = interp;
    }
  }

  int irStartY = 138; int irSpacing = 20; int irStartX = originX - (irSpacing * 2);
  uint8_t irBitsInverted = (~telemetry.irBits) & 0x1F;
  for(int i = 0; i < 5; i++) {
    int irX = irStartX + (i * irSpacing);
    if ((irBitsInverted & (1 << i)) != 0) {
      radar.fillCircle(irX, irStartY, 6, TFT_BLACK); radar.drawCircle(irX, irStartY, 7, TFT_WHITE);
    } else {
      radar.fillCircle(irX, irStartY, 6, TFT_WHITE); radar.drawCircle(irX, irStartY, 7, TFT_DARKGREY);
    }
  }
  presentRadar();

  if (highestAlert == 2) feedbackPlay(HAPTIC_DANGER_RED);
  else if (highestAlert == 1) feedbackPlay(HAPTIC_WARN_ORANGE);
}

// -----------------------------------------------------
// REUSABLE PID PAGE
// -----------------------------------------------------
void Display::drawPIDPage(uint8_t mode, uint8_t activeBtn, const TxPacket &tx, const RxPacket &telemetry) {
  menuSprite.fillSprite(TFT_BLACK);
  drawHeader(mode);

  menuSprite.setTextColor(TFT_WHITE);
  if (telemetry.ghostState == 1) {
    menuSprite.fillCircle(160, 45, 12, TFT_GREEN);
    menuSprite.drawCentreString("STATUS: RUNNING (AUTONOMOUS)", 160, 70, 2);
  } else {
    menuSprite.fillCircle(160, 45, 12, TFT_RED);
    menuSprite.drawCentreString("STATUS: STOPPED", 160, 70, 2);
  }
  menuSprite.drawCircle(160, 45, 14, TFT_WHITE);

  int bW = 75; int bY = 95;
  for (int i=0; i<3; i++) {
    int bX = 25 + (i * 90);
    uint16_t color = (activeBtn == i) ? TFT_YELLOW : TFT_DARKGREY;
    menuSprite.drawRoundRect(bX, bY, bW, 40, 4, color);

    char valBuf[16];
    if (i==0) snprintf(valBuf, sizeof(valBuf), "%d", (mode == MODE_GHOST_PATH) ? tx.tuneP_GP : tx.tuneP_LF);
    if (i==1) snprintf(valBuf, sizeof(valBuf), "%d", (mode == MODE_GHOST_PATH) ? tx.tuneI_GP : tx.tuneI_LF);
    if (i==2) snprintf(valBuf, sizeof(valBuf), "%d", (mode == MODE_GHOST_PATH) ? tx.tuneD_GP : tx.tuneD_LF);

    if(i==0) { menuSprite.setTextColor(TFT_RED); menuSprite.drawString("P", bX + 8, bY + 12, 4); }
    if(i==1) { menuSprite.setTextColor(TFT_GREEN); menuSprite.drawString("I", bX + 8, bY + 12, 4); }
    if(i==2) { menuSprite.setTextColor(TFT_BLUE); menuSprite.drawString("D", bX + 8, bY + 12, 4); }

    menuSprite.setTextColor(TFT_WHITE);
    menuSprite.drawString(valBuf, bX + 30, bY + 12, 4);
  }

  menuSprite.drawRoundRect(35, 145, 250, 20, 4, (activeBtn == 3) ? TFT_YELLOW : TFT_DARKGREY);
  menuSprite.setTextColor(TFT_WHITE); menuSprite.drawCentreString("SPEED %", 160, 147, 2);
  uint8_t spd = (mode == MODE_GHOST_PATH) ? tx.speed_GP : tx.speed_LF;
  menuSprite.fillRect(37, 147, map(spd, 0, 100, 0, 246), 16, TFT_CYAN);

  menuSprite.fillRoundRect(100, 175, 120, 25, 6, (activeBtn == 4) ? TFT_GREEN : blendColor(TFT_GREEN, 0.4));
  if (activeBtn == 4) menuSprite.drawRoundRect(98, 173, 124, 29, 8, TFT_WHITE);
  menuSprite.setTextColor(TFT_BLACK); menuSprite.drawCentreString(telemetry.ghostState == 1 ? "STOP" : "START", 160, 180, 2);

  menuSprite.pushSprite(0, 0);
}

// -----------------------------------------------------
// LAP TIMER (For Modes 2 & 3)
// -----------------------------------------------------
void Display::drawModeLapTimer(uint8_t mode, uint8_t activeBtn, const RxPacket &telemetry) {
  menuSprite.fillSprite(TFT_BLACK);
  drawHeader(mode);

  menuSprite.setTextColor(TFT_WHITE); menuSprite.drawCentreString("LAP TIMER", 160, 40, 2);

  uint32_t ms = telemetry.lapTimeMs;
  uint8_t mins = (ms / 60000); uint8_t secs = (ms % 60000) / 1000; uint16_t millisVal = (ms % 1000);
  char timeBuf[32]; snprintf(timeBuf, sizeof(timeBuf), "%02d:%02d:%03d", mins, secs, millisVal);
  menuSprite.setTextColor(TFT_CYAN); menuSprite.drawCentreString(timeBuf, 160, 75, 6);

  menuSprite.setTextColor(TFT_YELLOW);
  if (telemetry.lapState == 0) menuSprite.drawCentreString("IDLE", 160, 125, 2);
  else if (telemetry.lapState == 1) menuSprite.drawCentreString("ARMED (WAITING FOR TAPE)", 160, 125, 2);
  else if (telemetry.lapState == 2) menuSprite.drawCentreString("RUNNING", 160, 125, 2);
  else if (telemetry.lapState == 3) menuSprite.drawCentreString("FINISHED LAP!", 160, 125, 2);

  menuSprite.fillRoundRect(40, 165, 100, 30, 4, (activeBtn == 0) ? TFT_GREEN : blendColor(TFT_GREEN, 0.4));
  menuSprite.fillRoundRect(180, 165, 100, 30, 4, (activeBtn == 1) ? TFT_RED : blendColor(TFT_RED, 0.4));
  menuSprite.setTextColor(TFT_BLACK);
  menuSprite.drawCentreString("ARM TIMER", 90, 172, 2);
  menuSprite.drawCentreString("RESET", 230, 172, 2);

  menuSprite.pushSprite(0, 0);
}

// -----------------------------------------------------
// LINE FOLLOW & OBSTACLE MAP TRACE
// -----------------------------------------------------
void Display::drawModeMapTrace(uint8_t mode, const RxPacket &telemetry) {
  menuSprite.fillSprite(TFT_BLACK);
  drawHeader(mode);

  if (millis() - lastGpAdd > 150) {
    if (gpCount < MAX_PATH_POINTS) {
      gpRawX[gpCount] = telemetry.ghostX; gpRawY[gpCount] = telemetry.ghostY;
      gpCount++;
    }
    lastGpAdd = millis();
  }

  const int gridX = 160; const int gridY = 120;
  const int boxW = 300;  const int boxH = 150;
  menuSprite.drawRoundRect(10, 40, boxW, boxH, 6, TFT_DARKGREY);

  float minX = -20.0f, maxX = 20.0f, minY = -20.0f, maxY = 20.0f;
  for (int i = 0; i < gpCount; i++) {
    if (gpRawX[i] < minX) minX = gpRawX[i]; if (gpRawX[i] > maxX) maxX = gpRawX[i];
    if (gpRawY[i] < minY) minY = gpRawY[i]; if (gpRawY[i] > maxY) maxY = gpRawY[i];
  }
  if (telemetry.ghostX < minX) minX = telemetry.ghostX; if (telemetry.ghostX > maxX) maxX = telemetry.ghostX;
  if (telemetry.ghostY < minY) minY = telemetry.ghostY; if (telemetry.ghostY > maxY) maxY = telemetry.ghostY;

  float spanX = (maxX - minX) + 60.0f; float spanY = (maxY - minY) + 60.0f;
  float aspectScale = max(spanX / (boxW - 10), spanY / (boxH - 10));
  if (aspectScale < 0.2f) aspectScale = 0.2f;

  float centerX = (maxX + minX) / 2.0f; float centerY = (maxY + minY) / 2.0f;

  if (gpCount > 1) {
    for (int i = 0; i < gpCount - 1; i++) {
      int xA = gridX + ((gpRawX[i] - centerX) / aspectScale); int yA = gridY - ((gpRawY[i] - centerY) / aspectScale);
      int xB = gridX + ((gpRawX[i+1] - centerX) / aspectScale); int yB = gridY - ((gpRawY[i+1] - centerY) / aspectScale);
      if(xA > 12 && xA < 308 && yA > 42 && yA < 188 && xB > 12 && xB < 308 && yB > 42 && yB < 188) {
        menuSprite.drawLine(xA, yA, xB, yB, TFT_GREEN);
      }
    }
  }

  int rX = gridX + ((telemetry.ghostX - centerX) / aspectScale);
  int rY = gridY - ((telemetry.ghostY - centerY) / aspectScale);

  // Use MPU6050 Absolute Heading for perfect non-wiggling arrow!
  float chevronH = radians(telemetry.headingDeg) + 1.5708f;

  int tipX = rX + sin(chevronH) * 11; int tipY = rY - cos(chevronH) * 11;
  int leftX = rX + sin(chevronH - 2.5f) * 6; int leftY = rY - cos(chevronH - 2.5f) * 6;
  int rightX = rX + sin(chevronH + 2.5f) * 6; int rightY = rY - cos(chevronH + 2.5f) * 6;
  int indX = rX - sin(chevronH) * 2; int indY = rY + cos(chevronH) * 2;

  if(rX > 15 && rX < 305 && rY > 45 && rY < 185) {
    menuSprite.fillTriangle(tipX, tipY, leftX, leftY, indX, indY, TFT_CYAN);
    menuSprite.fillTriangle(tipX, tipY, rightX, rightY, indX, indY, TFT_CYAN);
    menuSprite.drawTriangle(tipX, tipY, leftX, leftY, indX, indY, TFT_WHITE);
    menuSprite.drawTriangle(tipX, tipY, rightX, rightY, indX, indY, TFT_WHITE);
  }
  menuSprite.pushSprite(0, 0);
}

// -----------------------------------------------------
// MODE 4: OBSTACLE AVOIDANCE MAP (70% Grid / 30% Radar - NO RED DOTS)
// -----------------------------------------------------
void Display::drawModeObstacleMap(uint8_t mode, const RxPacket &telemetry) {
  menuSprite.fillSprite(TFT_BLACK);
  drawHeader(mode);

  if (millis() - lastGpAdd > 150) {
    if (gpCount < MAX_PATH_POINTS) {
      gpRawX[gpCount] = telemetry.ghostX; gpRawY[gpCount] = telemetry.ghostY;
      gpCount++;
    }
    lastGpAdd = millis();
  }

  const int gridX = 110; const int gridY = 120;
  const int boxW = 200;  const int boxH = 150;
  menuSprite.drawRoundRect(10, 45, boxW, boxH, 6, TFT_DARKGREY);

  float minX = -20.0f, maxX = 20.0f, minY = -20.0f, maxY = 20.0f;
  for (int i = 0; i < gpCount; i++) {
    if (gpRawX[i] < minX) minX = gpRawX[i]; if (gpRawX[i] > maxX) maxX = gpRawX[i];
    if (gpRawY[i] < minY) minY = gpRawY[i]; if (gpRawY[i] > maxY) maxY = gpRawY[i];
  }
  if (telemetry.ghostX < minX) minX = telemetry.ghostX; if (telemetry.ghostX > maxX) maxX = telemetry.ghostX;
  if (telemetry.ghostY < minY) minY = telemetry.ghostY; if (telemetry.ghostY > maxY) maxY = telemetry.ghostY;

  float spanX = (maxX - minX) + 60.0f; float spanY = (maxY - minY) + 60.0f;
  float aspectScale = max(spanX / (boxW - 10), spanY / (boxH - 10));
  if (aspectScale < 0.2f) aspectScale = 0.2f;
  float centerX = (maxX + minX) / 2.0f; float centerY = (maxY + minY) / 2.0f;

  if (gpCount > 1) {
    for (int i = 0; i < gpCount - 1; i++) {
      int xA = gridX + ((gpRawX[i] - centerX) / aspectScale); int yA = gridY - ((gpRawY[i] - centerY) / aspectScale);
      int xB = gridX + ((gpRawX[i+1] - centerX) / aspectScale); int yB = gridY - ((gpRawY[i+1] - centerY) / aspectScale);
      if(xA > 12 && xA < 208 && yA > 47 && yA < 193 && xB > 12 && xB < 208 && yB > 47 && yB < 193) {
        menuSprite.drawLine(xA, yA, xB, yB, TFT_ORANGE);
      }
    }
  }

  int rX = gridX + ((telemetry.ghostX - centerX) / aspectScale);
  int rY = gridY - ((telemetry.ghostY - centerY) / aspectScale);
  float chevronH = radians(telemetry.headingDeg) + 1.5708f;

  int tipX = rX + sin(chevronH) * 11; int tipY = rY - cos(chevronH) * 11;
  int leftX = rX + sin(chevronH - 2.5f) * 6; int leftY = rY - cos(chevronH - 2.5f) * 6;
  int rightX = rX + sin(chevronH + 2.5f) * 6; int rightY = rY - cos(chevronH + 2.5f) * 6;
  int indX = rX - sin(chevronH) * 2; int indY = rY + cos(chevronH) * 2;

  if(rX > 15 && rX < 205 && rY > 50 && rY < 190) {
    menuSprite.fillTriangle(tipX, tipY, leftX, leftY, indX, indY, TFT_CYAN);
    menuSprite.fillTriangle(tipX, tipY, rightX, rightY, indX, indY, TFT_CYAN);
    menuSprite.drawTriangle(tipX, tipY, leftX, leftY, indX, indY, TFT_WHITE);
    menuSprite.drawTriangle(tipX, tipY, rightX, rightY, indX, indY, TFT_WHITE);
  }

  // --- 30% RADAR (Right Side) ---
  int radX = 265; int radY = 130;
  menuSprite.drawRoundRect(220, 45, 90, 150, 6, TFT_DARKGREY);
  menuSprite.fillRoundRect(radX - 15, radY - 6, 30, 12, 6, TFT_DARKGREY);

  const int rMaxLen = 45; const int rAngles[5] = {-90, -45, 0, 45, 90};
  RadarPoint pts[5];

  for (uint8_t i = 0; i < 5; i++) {
    uint16_t mm = telemetry.distanceMm[i]; uint16_t color = distanceColor(mm);
    int len = (mm == SCR_INVALID_DISTANCE_MM || mm > 2000) ? rMaxLen : constrain(map(mm, 0, 800, 10, rMaxLen), 10, rMaxLen);
    float a = radians(static_cast<float>(rAngles[i]));
    pts[i].x = radX + static_cast<int>(sin(a) * len); pts[i].y = radY - static_cast<int>(cos(a) * len);
    drawDottedRay(&menuSprite, radX, radY, pts[i].x, pts[i].y, color); menuSprite.fillCircle(pts[i].x, pts[i].y, 2, color);
  }
  menuSprite.pushSprite(0, 0);
}

// -----------------------------------------------------
// HAND FOLLOW SWEEP SCREEN (No Haptics)
// -----------------------------------------------------
void Display::drawModeFollow(uint8_t mode, const RxPacket &telemetry) {
  menuSprite.fillSprite(TFT_BLACK);
  drawHeader(mode);

  const int originX = 160; const int originY = 190; const int maxLen = 140; const int angles[5] = {-90, -45, 0, 45, 90};
  RadarPoint pts[5];

  for (uint8_t i = 0; i < 5; i++) {
    uint16_t mm = telemetry.distanceMm[i]; uint16_t color = distanceColor(mm);
    int len = (mm == SCR_INVALID_DISTANCE_MM || mm > 2000) ? maxLen : constrain(map(mm, 0, 800, 20, maxLen), 20, maxLen);
    float a = radians(static_cast<float>(angles[i]));
    pts[i].x = originX + static_cast<int>(sin(a) * len); pts[i].y = originY - static_cast<int>(cos(a) * len);
    drawDottedRay(&menuSprite, originX, originY, pts[i].x, pts[i].y, color); menuSprite.fillCircle(pts[i].x, pts[i].y, 4, color);
  }

  RadarPoint prevInterp = pts[0];
  for (int seg = 0; seg < 4; seg++) {
    RadarPoint p0 = (seg == 0) ? pts[0] : pts[seg - 1]; RadarPoint p1 = pts[seg]; RadarPoint p2 = pts[seg + 1]; RadarPoint p3 = (seg == 3) ? pts[4] : pts[seg + 2];
    for (int step = 1; step <= 8; step++) {
      RadarPoint interp; catmullRom(p0, p1, p2, p3, (float)step / 8.0f, interp);
      menuSprite.drawLine(prevInterp.x, prevInterp.y, interp.x, interp.y, TFT_WHITE); prevInterp = interp;
    }
  }

  menuSprite.fillRoundRect(originX - 25, originY - 10, 50, 20, 4, TFT_DARKGREY); menuSprite.pushSprite(0, 0);
}

// -----------------------------------------------------
// GHOST PATH UI
// -----------------------------------------------------
void Display::drawModeGhost(uint8_t mode, uint8_t ghostBtn, const RxPacket &telemetry) {
  menuSprite.fillSprite(TFT_BLACK);
  drawHeader(mode);

  if (telemetry.ghostState == 1 && (millis() - lastGpAdd > 120)) {
    if (gpCount < MAX_PATH_POINTS) {
      gpRawX[gpCount] = telemetry.ghostX; gpRawY[gpCount] = telemetry.ghostY;
      gpCount++;
    }
    lastGpAdd = millis();
  }

  const int gridX = 160; const int gridY = 100;
  const int boxW = 300;  const int boxH = 105;
  menuSprite.drawRoundRect(10, 45, boxW, boxH, 4, TFT_DARKGREY);

  float minX = -10.0f, maxX = 10.0f, minY = -10.0f, maxY = 10.0f;
  for (int i = 0; i < gpCount; i++) {
    if (gpRawX[i] < minX) minX = gpRawX[i]; if (gpRawX[i] > maxX) maxX = gpRawX[i];
    if (gpRawY[i] < minY) minY = gpRawY[i]; if (gpRawY[i] > maxY) maxY = gpRawY[i];
  }
  if (telemetry.ghostX < minX) minX = telemetry.ghostX; if (telemetry.ghostX > maxX) maxX = telemetry.ghostX;
  if (telemetry.ghostY < minY) minY = telemetry.ghostY; if (telemetry.ghostY > maxY) maxY = telemetry.ghostY;

  float spanX = (maxX - minX) + 40.0f; float spanY = (maxY - minY) + 40.0f;
  if (spanX < 1.0f) spanX = 1.0f; if (spanY < 1.0f) spanY = 1.0f;
  float aspectScale = max(spanX / (boxW - 10), spanY / (boxH - 10));
  if (aspectScale < 0.2f) aspectScale = 0.2f;

  float centerX = (maxX + minX) / 2.0f; float centerY = (maxY + minY) / 2.0f;

  if (gpCount > 1) {
    for (int i = 0; i < gpCount - 1; i++) {
      int xA = gridX + ((gpRawX[i] - centerX) / aspectScale); int yA = gridY - ((gpRawY[i] - centerY) / aspectScale);
      int xB = gridX + ((gpRawX[i+1] - centerX) / aspectScale); int yB = gridY - ((gpRawY[i+1] - centerY) / aspectScale);
      if(xA > 12 && xA < 308 && yA > 47 && yA < 148 && xB > 12 && xB < 308 && yB > 47 && yB < 148) {
        menuSprite.drawLine(xA, yA, xB, yB, TFT_MAGENTA);
      }
    }
  }

  int rX = gridX + ((telemetry.ghostX - centerX) / aspectScale);
  int rY = gridY - ((telemetry.ghostY - centerY) / aspectScale);
  float chevronH = radians(telemetry.headingDeg) + 1.5708f;

  int tipX = rX + sin(chevronH) * 11; int tipY = rY - cos(chevronH) * 11;
  int leftX = rX + sin(chevronH - 2.5f) * 6; int leftY = rY - cos(chevronH - 2.5f) * 6;
  int rightX = rX + sin(chevronH + 2.5f) * 6; int rightY = rY - cos(chevronH + 2.5f) * 6;
  int indX = rX - sin(chevronH) * 2; int indY = rY + cos(chevronH) * 2;

  if(rX > 15 && rX < 305 && rY > 50 && rY < 145) {
    menuSprite.fillTriangle(tipX, tipY, leftX, leftY, indX, indY, TFT_CYAN);
    menuSprite.fillTriangle(tipX, tipY, rightX, rightY, indX, indY, TFT_CYAN);
    menuSprite.drawTriangle(tipX, tipY, leftX, leftY, indX, indY, TFT_WHITE);
    menuSprite.drawTriangle(tipX, tipY, rightX, rightY, indX, indY, TFT_WHITE);
  }

  int sliderY = 158;
  menuSprite.drawFastHLine(20, sliderY, 280, TFT_DARKGREY);

  if (telemetry.ghostState == 2 && telemetry.ghostTimeTotal > 0) {
    float progressRatio = constrain((float)telemetry.ghostTimeProgress / telemetry.ghostTimeTotal, 0.0f, 1.0f);
    int progressW = progressRatio * 280;
    menuSprite.fillRect(20, sliderY - 1, progressW, 3, TFT_YELLOW);
    menuSprite.fillCircle(20 + progressW, sliderY, 4, TFT_WHITE);
  }

  menuSprite.setTextColor(TFT_WHITE);
  if (telemetry.ghostState == 1) {
    char clockBuf[32]; snprintf(clockBuf, sizeof(clockBuf), "REC: %02d:%02d", telemetry.ghostTimeTotal / 60, telemetry.ghostTimeTotal % 60);
    menuSprite.drawString(clockBuf, 20, 30, 2);
  } else if (telemetry.ghostState == 2) {
    uint16_t elapsed = telemetry.ghostTimeProgress;
    uint16_t remaining = (telemetry.ghostTimeTotal > elapsed) ? (telemetry.ghostTimeTotal - elapsed) : 0;
    char elapsedBuf[32]; char remainingBuf[32];
    snprintf(elapsedBuf, sizeof(elapsedBuf), "%02d:%02d", elapsed / 60, elapsed % 60);
    snprintf(remainingBuf, sizeof(remainingBuf), "-%02d:%02d", remaining / 60, remaining % 60);
    menuSprite.drawString(elapsedBuf, 20, 130, 2); menuSprite.drawRightString(remainingBuf, 300, 130, 2);
    menuSprite.drawCentreString("PLAYING FORWARD", 160, 30, 2);
  } else if (telemetry.ghostState == 3) {
    menuSprite.drawCentreString("TURNING AROUND...", 160, 30, 2);
  } else menuSprite.drawString("STANDBY", 20, 30, 2);

  const char* labels[3] = {"RECORD", "STOP", "HOME"};
  uint16_t baseColors[3] = {TFT_RED, TFT_LIGHTGREY, TFT_GREEN};

  for (int b = 0; b < 3; b++) {
    int bX = 20 + (b * 95); int bY = 170;
    if (ghostBtn == b) {
      menuSprite.fillRoundRect(bX, bY, 85, 30, 6, baseColors[b]);
      menuSprite.drawRoundRect(bX - 2, bY-2, 89, 34, 8, TFT_WHITE);
      menuSprite.setTextColor(TFT_BLACK);
    } else {
      menuSprite.drawRoundRect(bX, bY, 85, 30, 6, blendColor(baseColors[b], 0.6));
      menuSprite.setTextColor(blendColor(baseColors[b], 0.8));
    }
    menuSprite.drawCentreString(labels[b], bX + 42, bY+7, 2);
  }
  menuSprite.pushSprite(0, 0);
}

// -----------------------------------------------------
// SHAPE DRAWING UI
// -----------------------------------------------------
void Display::drawModeShape(uint8_t mode, uint8_t activeBtn, uint8_t sizeCm, const RxPacket &telemetry) {
  menuSprite.fillSprite(TFT_BLACK);
  drawHeader(mode);

  menuSprite.setTextColor(TFT_WHITE);
  if (telemetry.ghostState == 1) {
    menuSprite.drawCentreString("DRAWING IN PROGRESS...", 160, 35, 2);
    float t = (millis() % 4000) / 4000.0f;
    int cx = 160, cy = 90, r = 35; int ax = cx, ay = cy;

    if (activeBtn == 0) {
      if (t < 0.25) { ax = cx - r + (t*4)*(r*2); ay = cy - r; }
      else if (t < 0.5) { ax = cx + r; ay = cy - r + ((t-0.25)*4)*(r*2); }
      else if (t < 0.75) { ax = cx + r - ((t-0.5)*4)*(r*2); ay = cy + r; }
      else { ax = cx - r; ay = cy + r - ((t-0.75)*4)*(r*2); }
      menuSprite.drawRect(cx - r, cy - r, r*2, r*2, TFT_DARKGREY);
    }
    else if (activeBtn == 1) {
      if (t < 0.33) { ax = cx - r + (t*3)*(r*2); ay = cy + r; }
      else if (t < 0.66) { ax = cx + r - ((t-0.33)*3)*r; ay = cy + r - ((t-0.33)*3)*(r*2); }
      else { ax = cx - ((t-0.66)*3)*r; ay = cy - r + ((t-0.66)*3)*(r*2); }
      menuSprite.drawTriangle(cx, cy-r, cx+r, cy+r, cx-r, cy+r, TFT_DARKGREY);
    }
    else if (activeBtn == 2) {
      ax = cx + cos(t * PI * 2) * r; ay = cy + sin(t * PI * 2) * r;
      menuSprite.drawCircle(cx, cy, r, TFT_DARKGREY);
    }
    else if (activeBtn == 3) {
      ax = cx + (sin(t * PI * 2) * r * 1.5); ay = cy + (sin(t * PI * 4) * r * 0.5);
    }
    menuSprite.fillCircle(ax, ay, 5, TFT_YELLOW);

  } else menuSprite.drawCentreString("SELECT SHAPE & SIZE", 160, 35, 2);

  int sX = 40; int sY = 145; int sW = 240;
  menuSprite.drawFastHLine(sX, sY, sW, TFT_DARKGREY); menuSprite.drawFastHLine(sX, sY+1, sW, TFT_DARKGREY);
  float ratio = (sizeCm - 20.0f) / 180.0f;
  int thumbX = sX + (ratio * sW);
  menuSprite.fillCircle(thumbX, sY, 8, TFT_ORANGE); menuSprite.drawCircle(thumbX, sY, 10, TFT_WHITE);

  char sizeBuf[32]; snprintf(sizeBuf, sizeof(sizeBuf), "SIZE: %d cm", sizeCm);
  menuSprite.setTextColor(TFT_ORANGE); menuSprite.drawCentreString(sizeBuf, 160, 120, 4);

  const char* labels[4] = {"SQUARE", "TRI", "CIRCLE", "INFIN"};
  uint16_t baseColors[4] = {TFT_BLUE, TFT_RED, TFT_GREEN, TFT_PURPLE};

  for (int b = 0; b < 4; b++) {
    int bW = 70; int bX = 10 + (b * 76); int bY = 170;
    if (activeBtn == b) {
      menuSprite.fillRoundRect(bX, bY, bW, 30, 6, baseColors[b]);
      menuSprite.drawRoundRect(bX - 2, bY - 2, bW + 4, 34, 8, TFT_WHITE);
      menuSprite.setTextColor(TFT_BLACK);
    } else {
      menuSprite.drawRoundRect(bX, bY, bW, 30, 6, blendColor(baseColors[b], 0.6));
      menuSprite.setTextColor(TFT_WHITE);
    }
    menuSprite.drawCentreString(labels[b], bX + (bW / 2), bY + 7, 2);
  }
  menuSprite.pushSprite(0, 0);
}

void Display::drawModeTouch(uint8_t mode, uint8_t ampx10, const RxPacket &telemetry) {
  menuSprite.fillSprite(TFT_BLACK);
  drawHeader(mode);

  menuSprite.setTextColor(TFT_WHITE);
  menuSprite.drawCentreString("PUSH ROBOT TO TEACH", 160, 40, 4);

  if (telemetry.ghostState == 1) {
    menuSprite.setTextColor(TFT_GREEN); menuSprite.drawCentreString("PLAYING BACK...", 160, 80, 4);
  } else {
    menuSprite.setTextColor(TFT_DARKGREY); menuSprite.drawCentreString("WAITING FOR TOUCH...", 160, 80, 4);
  }

  int sX = 160; int sY_top = 110; int sY_bot = 160;
  menuSprite.drawFastHLine(sX - 100, sY_bot, 200, TFT_DARKGREY);
  menuSprite.drawFastVLine(sX, sY_top, sY_bot - sY_top, TFT_DARKGREY);
  menuSprite.drawFastVLine(sX+1, sY_top, sY_bot - sY_top, TFT_DARKGREY);

  float ratio = (ampx10 - 10.0f) / 20.0f;
  int thumbY = sY_bot - (ratio * (sY_bot - sY_top));
  menuSprite.fillCircle(sX, thumbY, 8, TFT_CYAN); menuSprite.drawCircle(sX, thumbY, 10, TFT_WHITE);

  char ampBuf[32]; snprintf(ampBuf, sizeof(ampBuf), "AMP: %d.%dx", ampx10 / 10, ampx10 % 10);
  menuSprite.setTextColor(TFT_CYAN); menuSprite.drawCentreString(ampBuf, 160, 175, 4);

  menuSprite.pushSprite(0, 0);
}

// -----------------------------------------------------
// MODE 13: ARTIFICIAL HORIZON
// -----------------------------------------------------
void Display::drawModeHorizon(const RxPacket &telemetry) {
  menuSprite.fillSprite(TFT_BLACK);
  drawHeader(MODE_HORIZON);

  int cx = 160, cy = 130, r = 80;

  // Calculate offsets based on pitch and roll from robot MPU6050
  float pitch = telemetry.pitchDeg;
  float roll = telemetry.rollDeg;

  // Convert to radians for drawing
  float rollRad = radians(roll);

  // Center translation based on pitch
  int yOffset = map(constrain(pitch, -45, 45), -45, 45, -r, r);

  // Draw Artificial Horizon Circle Mask
  menuSprite.fillCircle(cx, cy, r, tft.color565(139, 69, 19)); // Brown Ground

  // To draw the sky, we draw a massive blue rectangle rotated and shifted
  int w = r * 3;
  int h = r * 3;
  // Pivot point is cx, cy
  float s = sin(rollRad);
  float c = cos(rollRad);

  for(int x = -w/2; x < w/2; x++) {
    for(int y = -h; y < yOffset; y++) {
      int rotX = cx + (x * c - y * s);
      int rotY = cy + (x * s + y * c);

      // Mask it to the circle
      if(pow(rotX - cx, 2) + pow(rotY - cy, 2) <= r*r) {
        menuSprite.drawPixel(rotX, rotY, TFT_BLUE); // Blue Sky
      }
    }
  }

  // Draw Horizon Divider Line
  int lX1 = cx + (-r * c - yOffset * s); int lY1 = cy + (-r * s + yOffset * c);
  int lX2 = cx + (r * c - yOffset * s);  int lY2 = cy + (r * s + yOffset * c);
  menuSprite.drawLine(lX1, lY1, lX2, lY2, TFT_WHITE);

  // Draw Fixed Crosshairs
  menuSprite.drawFastHLine(cx - 30, cy, 20, TFT_YELLOW);
  menuSprite.drawFastHLine(cx + 10, cy, 20, TFT_YELLOW);
  menuSprite.fillCircle(cx, cy, 2, TFT_YELLOW);

  // Add "Calibrate" Button hint at the bottom
  menuSprite.setTextColor(TFT_WHITE);
  menuSprite.drawCentreString("PRESS 'OK' TO CALIBRATE GYRO", 160, 220, 2);

  menuSprite.pushSprite(0, 0);
}

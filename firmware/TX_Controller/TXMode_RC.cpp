#include "TXMode_RC.h"
#include "Radio.h"
#include <math.h>

namespace {
constexpr uint16_t kTheme = TFT_CYAN, kMuted = 0x4208, kGrid = 0x2104;
constexpr int kRadarX = 232, kRadarY = 143, kRadius = 80;
constexpr float kRayX[5] = {-1, -0.707107f, 0, 0.707107f, 1};
constexpr float kRayY[5] = {0, -0.707107f, -1, -0.707107f, 0};

bool validRange(uint16_t mm) { return mm > 0 && mm < 2000; }
}

void TXMode_RC::init() {
  lastInput = InputState{}; alert_ = 0; moving_ = false; pulseAt_ = millis() - 900U;
}
bool TXMode_RC::live(const RxPacket& t) const {
  return radioIsLinkFresh(LINK_TIMEOUT_MS) && t.linkOk && t.activeMode == MODE_RC_CONTROL;
}
void TXMode_RC::updateInput(const InputState& input, const RxPacket& t, TxPacket& packet) {
  lastInput = input;
  packet.mode = MODE_RC_CONTROL; packet.joyX = input.joyX; packet.joyY = input.joyY;
  packet.buttons = 0;
  updateFeedback(t);
}
void TXMode_RC::updateFeedback(const RxPacket& t) {
  const uint32_t now = millis();
  uint8_t next = 0;
  if (live(t)) for (uint8_t i = 0; i < 5; ++i) {
    const uint16_t mm = t.distanceMm[i];
    if (validRange(mm)) next = max(next, static_cast<uint8_t>(mm <= 120 ? 2 : mm <= 300 ? 1 : 0));
  }
  const bool moving = abs(lastInput.joyX) > 5 || abs(lastInput.joyY) > 5;
  if (next) {
    const uint32_t period = next == 2 ? 450U : 900U;
    if ((next != alert_ && now - pulseAt_ >= 180U) || now - pulseAt_ >= period) {
      feedbackPlay(next == 2 ? HAPTIC_CLICK : HAPTIC_WARN_ORANGE); pulseAt_ = now;
    }
  } else if (alert_) {
    feedbackStop();
  } else if (live(t) && moving_ && !moving && now - pulseAt_ >= 250U) {
    feedbackPlay(HAPTIC_TICK); pulseAt_ = now;
  }
  alert_ = next; moving_ = moving;
}
uint16_t TXMode_RC::distanceColor(uint16_t mm) {
  if (!validRange(mm)) return kMuted;
  return mm <= 120 ? TFT_RED : mm <= 300 ? TFT_ORANGE : TFT_YELLOW;
}

void TXMode_RC::drawStick(TFT_eSprite& s) const {
  constexpr int cx = 67, cy = 105, radius = 43;
  s.drawCircle(cx, cy, radius, kTheme);
  s.drawCircle(cx, cy, radius / 2, kGrid);
  s.drawLine(cx-radius, cy, cx+radius, cy, kMuted);
  s.drawLine(cx, cy-radius, cx, cy+radius, kMuted);
  const float x = constrain(static_cast<int>(lastInput.joyX), -100, 100) / 100.0f;
  const float y = constrain(static_cast<int>(lastInput.joyY), -100, 100) / 100.0f;
  const float scale = 36.0f / max(1.0f, sqrtf(x*x+y*y));
  const int dx = cx + static_cast<int>(x*scale), dy = cy - static_cast<int>(y*scale);
  s.drawLine(cx, cy, dx, dy, kTheme);
  s.drawCircle(dx, dy, 7, kMuted); s.fillCircle(dx, dy, 4, kTheme);
  s.fillCircle(cx, cy, 1, TFT_WHITE);
  char value[24];
  s.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  snprintf(value, sizeof(value), "X %+04d  Y %+04d", lastInput.joyX, lastInput.joyY);
  s.drawString(value, 10, 165, 1);
  s.setTextColor(kTheme, TFT_BLACK);
  s.drawString(abs(lastInput.joyX) <= 5 && abs(lastInput.joyY) <= 5 ? "NEUTRAL" : "DRIVING", 10, 185, 2);
}

void TXMode_RC::drawRadar(TFT_eSprite& s, const RxPacket& t, bool online) const {
  s.fillRoundRect(kRadarX-25, kRadarY-10, 50, 20, 8, TFT_DARKGREY);
  RadarPoint points[5]; bool valid[5];
  for (uint8_t i = 0; i < 5; ++i) {
    const uint16_t mm = t.distanceMm[i]; valid[i] = online && validRange(mm);
    const int length = valid[i] ? constrain(static_cast<int>(map(mm, 0, 800, 10, kRadius)), 10, kRadius) : kRadius;
    points[i].x = kRadarX + static_cast<int>(kRayX[i]*length);
    points[i].y = kRadarY + static_cast<int>(kRayY[i]*length);
    const uint16_t color = valid[i] ? distanceColor(mm) : kMuted;
    for (int step = 1; step <= 18; step += 2)
      s.fillCircle(kRadarX + (points[i].x-kRadarX)*step/18,
          kRadarY + (points[i].y-kRadarY)*step/18, 2, color);
    if (valid[i]) s.fillCircle(points[i].x, points[i].y, 3, color);
    else s.drawCircle(points[i].x, points[i].y, 2, kMuted);
  }
  // Connect only adjacent known samples; gaps are never drawn as measured walls.
  for (uint8_t i = 0; i < 4; ++i) {
    if (!valid[i] || !valid[i+1]) continue;
    const auto p0 = (i && valid[i-1]) ? points[i-1] : points[i];
    const auto p1 = points[i], p2 = points[i+1];
    const auto p3 = (i<3 && valid[i+2]) ? points[i+2] : p2;
    auto prev = p1;
    for (int step = 1; step <= 8; ++step) {
      const float u = step/8.0f, u2 = u*u, u3 = u2*u;
      RadarPoint p;
      p.x = constrain(static_cast<int>(0.5f*((2*p1.x)+(-p0.x+p2.x)*u+(2*p0.x-5*p1.x+4*p2.x-p3.x)*u2+(-p0.x+3*p1.x-3*p2.x+p3.x)*u3)), 149, 315);
      p.y = constrain(static_cast<int>(0.5f*((2*p1.y)+(-p0.y+p2.y)*u+(2*p0.y-5*p1.y+4*p2.y-p3.y)*u2+(-p0.y+3*p1.y-3*p2.y+p3.y)*u3)), 61, 146);
      s.drawLine(prev.x, prev.y, p.x, p.y, TFT_WHITE); prev = p;
    }
  }
  const char* names[] = {"L90","L45","F","R45","R90"};
  s.setTextDatum(TC_DATUM);
  for (uint8_t i = 0; i < 5; ++i) {
    const int x = 162 + i*34;
    s.setTextColor(TFT_LIGHTGREY, TFT_BLACK); s.drawString(names[i], x, 157, 1);
    char number[8]; if (valid[i]) snprintf(number, sizeof(number), "%u", t.distanceMm[i]); else snprintf(number, sizeof(number), "--");
    s.setTextColor(valid[i] ? distanceColor(t.distanceMm[i]) : kMuted, TFT_BLACK);
    s.drawString(number, x, 170, 1);
    const bool active = online && (t.irBits & (1U << i));
    const int irX = kRadarX - 40 + i*20;
    s.fillCircle(irX, 197, 6, active ? TFT_WHITE : TFT_BLACK);
    s.drawCircle(irX, 197, 7, active ? TFT_DARKGREY : TFT_WHITE);
  }
  s.setTextDatum(TL_DATUM);
}

void TXMode_RC::updateDisplay(Display& display, const RxPacket& t) {
  auto& s = display.menuSprite;
  const bool online = live(t);
  s.fillSprite(TFT_BLACK); s.setTextDatum(TL_DATUM);
  s.fillRect(0, 0, 320, 27, kTheme);
  s.setTextColor(TFT_BLACK, kTheme); s.drawString("RC CONTROL", 10, 5, 2);
  s.drawRightString("MANUAL", 310, 9, 1);
  s.setTextColor(kTheme, TFT_BLACK);
  s.drawString("JOYSTICK", 10, 37, 1);
  s.drawString("PROXIMITY / mm", 150, 37, 1);
  s.setTextColor(online ? TFT_LIGHTGREY : TFT_RED, TFT_BLACK);
  s.drawString(online ? "180 DEG" : "NO LINK", 150, 51, 1);
  s.drawLine(136, 36, 136, 203, kGrid);
  drawStick(s); drawRadar(s, t, online);
  s.setTextColor(TFT_LIGHTGREY, TFT_BLACK); s.drawString("IR", 150, 183, 1);
  display.presentContent(s);
}
void TXMode_RC::exit() { alert_ = 0; moving_ = false; feedbackStop(); }

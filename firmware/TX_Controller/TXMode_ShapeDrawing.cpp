#include "TXMode_ShapeDrawing.h"
#include "Config.h"
#include "Feedback.h"
#include "Radio.h"
#include <math.h>

namespace {
constexpr uint16_t kTheme = 0xF81F, kPanel = 0x10A2;
constexpr uint16_t kOkMs = 410, kPulseMs = 180;
bool drawing(uint8_t state) {
  return state == SHAPE_RUNNING || state == SHAPE_SETTLING || state == SHAPE_TOF_PAUSED;
}
}

void TXMode_ShapeDrawing::init() {
  selected_ = 3; held_ = NAV_NONE; pendingOk_ = false; command_ = SHAPE_CMD_NONE;
  trailCount_ = 0; telemetryAt_ = UINT32_MAX; elapsed_ = 0; wasRunning_ = false; showResult_ = false;
  preferencesOpen_ = preferences_.begin("shapedrive", false);
  if (preferencesOpen_) {
    shape_ = preferences_.getUChar("shape", SHAPE_SQUARE);
    size_ = preferences_.getUChar("size", 60);
    speed_ = preferences_.getUChar("speed", 100);
  }
  if (shape_ >= SHAPE_COUNT) shape_ = SHAPE_SQUARE;
  size_ = constrain(size_ / 10 * 10, shapeMinimumSize(shape_), SHAPE_MAX_SIZE_CM);
  speed_ = constrain(speed_ / 10 * 10, SHAPE_MIN_SPEED, SHAPE_MAX_SPEED);
  previewShape_ = 255; dirty_ = true; changedAt_ = millis();
}

void TXMode_ShapeDrawing::exit() {
  save();
  if (preferencesOpen_) preferences_.end();
  preferencesOpen_ = false; pendingOk_ = false; command_ = SHAPE_CMD_NONE; held_ = NAV_NONE;
}

bool TXMode_ShapeDrawing::live(const RxPacket& t) const {
  return radioIsLinkFresh(LINK_TIMEOUT_MS) && t.linkOk && t.activeMode == MODE_SHAPE_DRAWING;
}
bool TXMode_ShapeDrawing::moving(const RxPacket& t) const { return live(t) && shapeMoving(t.ghostState); }

void TXMode_ShapeDrawing::adjust(int direction, uint32_t now) {
  if (selected_ > 2) return;
  if (selected_ == 0) {
    shape_ = (shape_ + SHAPE_COUNT + direction) % SHAPE_COUNT;
    size_ = max(size_, shapeMinimumSize(shape_));
  } else if (selected_ == 1) {
    size_ = constrain(static_cast<int>(size_) + direction * 10, shapeMinimumSize(shape_), SHAPE_MAX_SIZE_CM);
  } else speed_ = constrain(static_cast<int>(speed_) + direction * 10, SHAPE_MIN_SPEED, SHAPE_MAX_SPEED);
  dirty_ = true; changedAt_ = now; trailCount_ = 0; showResult_ = false;
  feedbackPlay(HAPTIC_TICK);
}

void TXMode_ShapeDrawing::execute(const RxPacket& t, uint32_t now) {
  if (command_ != SHAPE_CMD_NONE) return;
  if (!live(t)) {
    if (selected_ != 4) return;
    command_ = SHAPE_CMD_STOP;
  } else if (moving(t)) command_ = SHAPE_CMD_STOP;
  else if (selected_ == 3) command_ = SHAPE_CMD_CALIBRATE;
  else if (shapeFault(t.ghostState)) command_ = SHAPE_CMD_STOP;
  else if (selected_ == 4) command_ = SHAPE_CMD_START;
  else return;
  if (command_ == SHAPE_CMD_START || command_ == SHAPE_CMD_CALIBRATE) {
    trailCount_ = 0; selected_ = 4; showResult_ = false;
  }
  commandAt_ = now; feedbackPlay(HAPTIC_CLICK);
}

void TXMode_ShapeDrawing::updateInput(const InputState& input, const RxPacket& t, TxPacket& packet) {
  const uint32_t now = millis();
  if (command_ != SHAPE_CMD_NONE && now - commandAt_ >= kPulseMs) command_ = SHAPE_CMD_NONE;
  if (input.navNewPress) {
    if (input.nav != NAV_OK) pendingOk_ = false;
    if (input.nav == NAV_OK) { pendingOk_ = true; okAt_ = now; }
    else if (!moving(t) || t.ghostState != SHAPE_CALIBRATING) {
      if (input.nav == NAV_LEFT || input.nav == NAV_RIGHT) {
        selected_ = constrain(static_cast<int>(selected_) + (input.nav == NAV_RIGHT ? 1 : -1), moving(t) ? 2 : 0, 4);
        held_ = NAV_NONE; feedbackPlay(HAPTIC_TICK);
      } else if (input.nav == NAV_UP || input.nav == NAV_DOWN) {
        held_ = input.nav; heldAt_ = repeatAt_ = now;
        if (!moving(t) || selected_ == 2) adjust(input.nav == NAV_UP ? 1 : -1, now);
      }
    }
  }
  if (input.nav != held_) held_ = NAV_NONE;
  if ((!moving(t) || (selected_ == 2 && t.ghostState != SHAPE_CALIBRATING)) && (held_ == NAV_UP || held_ == NAV_DOWN) &&
      now - heldAt_ >= 450 && now - repeatAt_ >= 100) {
    adjust(held_ == NAV_UP ? 1 : -1, now); repeatAt_ = now;
  }
  if (pendingOk_ && now - okAt_ > kOkMs) { pendingOk_ = false; execute(t, now); }
  if (dirty_ && now - changedAt_ >= 1200) save();
  recordTrail(t);
  packet.mode = MODE_SHAPE_DRAWING;
  packet.joyX = input.joyX; packet.joyY = input.joyY;
  packet.tuneP_GP = shape_; packet.shapeSizeCm = size_; packet.speed_GP = speed_;
  packet.touchAmpx10 = SHAPE_SIGNATURE; packet.buttons = command_;
}

void TXMode_ShapeDrawing::save() {
  if (!preferencesOpen_ || !dirty_) return;
  dirty_ = !(preferences_.putUChar("shape", shape_) == 1 &&
      preferences_.putUChar("size", size_) == 1 && preferences_.putUChar("speed", speed_) == 1);
  changedAt_ = millis();
}

void TXMode_ShapeDrawing::recordTrail(const RxPacket& t) {
  if (!live(t) || t.uptimeMs == telemetryAt_) return;
  telemetryAt_ = t.uptimeMs;
  const bool running = drawing(t.ghostState);
  if (running) showResult_ = true;
  if (running && (!wasRunning_ || t.lapTimeMs < elapsed_)) trailCount_ = 0;
  wasRunning_ = running; elapsed_ = t.lapTimeMs;
  if (!running && (t.ghostState != SHAPE_DONE || !showResult_)) return;
  if (trailCount_ > 0 && abs(t.ghostX - trail_[trailCount_-1].x) + abs(t.ghostY - trail_[trailCount_-1].y) < 3) return;
  if (trailCount_ == 192) {
    for (uint16_t i = 1; i < 96; ++i) trail_[i] = trail_[i * 2];
    trailCount_ = 96;
  }
  trail_[trailCount_++] = {t.ghostX, t.ghostY};
}

const char* TXMode_ShapeDrawing::status(const RxPacket& t) const {
  if (!radioIsLinkFresh(LINK_TIMEOUT_MS)) return "OFFLINE";
  if (!live(t)) return "WAITING FOR ROBOT";
  switch (t.ghostState) {
    case SHAPE_MANUAL: return "MANUAL RC";
    case SHAPE_CALIBRATING: return "CALIBRATING WHEELS";
    case SHAPE_RUNNING: return "DRIVING SHAPE";
    case SHAPE_SETTLING: return "FINISHING SEGMENT";
    case SHAPE_DONE: return "SHAPE COMPLETE";
    case SHAPE_STOPPED: return "STOPPED";
    case SHAPE_SENSOR_FAULT: return "ENCODER FAULT";
    case SHAPE_STALLED: return "WHEEL / TRACKING FAULT";
    case SHAPE_TIMEOUT: return "MOTION TIMED OUT";
    case SHAPE_BOUNDARY: return "ODOMETRY AREA LIMIT";
    case SHAPE_NEEDS_CALIBRATION: return "CALIBRATE FIRST";
    case SHAPE_OBSTACLE: return "OBSTACLE - STOPPED";
    case SHAPE_TOF_FAULT: return "FRONT SENSOR WAIT";
    case SHAPE_TOF_PAUSED: return "TOF PAUSE - RECOVERING";
    default: return "WAITING FOR ROBOT";
  }
}

void TXMode_ShapeDrawing::drawPreview(TFT_eSprite& s, const RxPacket& t) {
  const bool actual = live(t) && (drawing(t.ghostState) || (t.ghostState == SHAPE_DONE && showResult_));
  const uint8_t shape = actual ? t.lapState : shape_;
  const uint8_t size = actual ? static_cast<uint8_t>(t.ghostTimeTotal) : size_;
  if (shape != previewShape_ || size != previewSize_) {
    if (!preview_.build(shape, size)) return;
    previewShape_ = shape; previewSize_ = size;
  }
  const float width = preview_.maxX() - preview_.minX(), height = preview_.maxY() - preview_.minY();
  const float scale = fminf(156.0f / fmaxf(width, 1), 116.0f / fmaxf(height, 1));
  const float midX = (preview_.minX() + preview_.maxX()) * 0.5f;
  const float midY = (preview_.minY() + preview_.maxY()) * 0.5f;
  auto px = [&](float x) { return constrain(static_cast<int>(lroundf(94 + (x - midX) * scale)), 10, 178); };
  auto py = [&](float y) { return constrain(static_cast<int>(lroundf(119 - (y - midY) * scale)), 55, 183); };
  ShapePose previous = preview_.sample(0);
  for (uint16_t i = 1; i <= 160; ++i) {
    const ShapePose next = preview_.sample(i / 160.0f);
    s.drawLine(px(previous.x), py(previous.y), px(next.x), py(next.y), TFT_DARKGREY);
    previous = next;
  }
  if (trailCount_ > 1) for (uint16_t i = 1; i < trailCount_; ++i)
    s.drawLine(px(trail_[i-1].x), py(trail_[i-1].y), px(trail_[i].x), py(trail_[i].y), kTheme);
  ShapePose marker = actual ? ShapePose{static_cast<float>(t.ghostX), static_cast<float>(t.ghostY), t.headingDeg * PI / 180.0f} :
      preview_.sample((millis() % 6000) / 6000.0f);
  if (!actual && trailCount_ > 0) marker = {static_cast<float>(trail_[trailCount_-1].x), static_cast<float>(trail_[trailCount_-1].y), 0};
  s.drawCircle(px(0), py(0), 3, TFT_LIGHTGREY);
  s.fillCircle(px(marker.x), py(marker.y), 3, actual ? TFT_WHITE : kTheme);
  s.drawLine(px(marker.x), py(marker.y), px(marker.x + cosf(marker.heading) * 8 / scale),
      py(marker.y + sinf(marker.heading) * 8 / scale), TFT_WHITE);
  char text[40];
  snprintf(text, sizeof(text), "AREA %dx%d cm", static_cast<int>(lroundf(width / 10)) + 50,
      static_cast<int>(lroundf(height / 10)) + 50);
  s.setTextDatum(TL_DATUM); s.setTextColor(TFT_LIGHTGREY, TFT_BLACK); s.drawString(text, 8, 191, 1);
  if (actual) snprintf(text, sizeof(text), "%u%%", static_cast<unsigned>(min(t.ghostTimeProgress / 10, 100)));
  else snprintf(text, sizeof(text), "PREVIEW");
  s.setTextDatum(MR_DATUM); s.setTextColor(kTheme, TFT_BLACK); s.drawString(text, 180, 203, 1);
  if (actual) {
    snprintf(text, sizeof(text), "W %d/%d mm/s", static_cast<int>(t.pitchDeg) * 2,
        static_cast<int>(t.rollDeg) * 2);
    s.setTextDatum(TL_DATUM); s.drawString(text, 8, 200, 1);
  }
}

void TXMode_ShapeDrawing::drawControls(TFT_eSprite& s, const RxPacket& t) const {
  const bool locked = moving(t);
  const char* labels[] = {"SHAPE", "PATH cm", "SPEED mm/s"};
  for (uint8_t i = 0; i < 3; ++i) {
    const int y = 54 + i * 36;
    s.fillRoundRect(190, y, 122, 32, 4, kPanel);
    s.drawRoundRect(190, y, 122, 32, 4, (!locked || (i == 2 && t.ghostState != SHAPE_CALIBRATING)) && selected_ == i ? TFT_WHITE : TFT_DARKGREY);
    s.setTextDatum(TC_DATUM); s.setTextColor(TFT_LIGHTGREY, kPanel); s.drawString(labels[i], 251, y + 3, 1);
    s.setTextColor(kTheme, kPanel);
    if (i == 0) s.drawString(shapeName(shape_), 251, y + 13, 2);
    else s.drawNumber(i == 1 ? size_ : speed_, 251, y + 13, 2);
  }
  s.fillRoundRect(190, 163, 122, 18, 3, kPanel);
  s.drawRoundRect(190, 163, 122, 18, 3, !locked && selected_ == 3 ? TFT_WHITE : TFT_DARKGREY);
  s.setTextDatum(MC_DATUM); s.setTextColor(locked ? TFT_DARKGREY : TFT_LIGHTGREY, kPanel);
  s.drawString(live(t) && (t.flags & SHAPE_FLAG_CALIBRATED) ? "RECALIBRATE" : "CALIBRATE", 251, 172, 1);
  const bool fault = live(t) && shapeFault(t.ghostState);
  const uint16_t color = locked || fault ? TFT_RED : kTheme;
  s.fillRoundRect(190, 185, 122, 20, 3, selected_ == 4 || locked ? color : kPanel);
  s.drawRoundRect(190, 185, 122, 20, 3, selected_ == 4 || locked ? TFT_WHITE : TFT_DARKGREY);
  s.setTextColor(selected_ == 4 || locked ? TFT_BLACK : TFT_WHITE);
  s.drawString(!live(t) || locked ? "STOP" : fault ? "RESET" : "START", 251, 195, 2);
}

void TXMode_ShapeDrawing::updateDisplay(Display& display, const RxPacket& t) {
  TFT_eSprite& s = display.menuSprite;
  s.fillSprite(TFT_BLACK); s.fillRect(0, 0, 320, 27, kTheme);
  s.setTextDatum(TL_DATUM); s.setTextColor(TFT_BLACK, kTheme); s.drawString("SHAPE DRAWING", 10, 5, 2);
  s.setTextDatum(MR_DATUM);
  if (live(t) && (t.ghostState == SHAPE_TOF_FAULT || t.ghostState == SHAPE_TOF_PAUSED)) {
    const uint8_t mask = t.ghostTimeTotal >> 8;
    char rays[24];
    snprintf(rays, sizeof(rays), "%s%s%s", mask & 2 ? "L45 " : "", mask & 4 ? "F " : "", mask & 8 ? "R45" : "");
    s.drawString(rays, 310, 13, 1);
  } else s.drawString("ENCODERS", 310, 13, 1);
  s.setTextDatum(TL_DATUM); s.setTextColor(live(t) && shapeFault(t.ghostState) ? TFT_RED : kTheme, TFT_BLACK);
  s.drawString(status(t), 10, 34, 2);
  drawPreview(s, t); drawControls(s, t);
  s.setTextDatum(TL_DATUM); display.presentContent(s);
}

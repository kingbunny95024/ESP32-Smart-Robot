#include "TXMode_SensorTest.h"
#include "Config.h"
#include "Feedback.h"
#include "ImuModel.h"
#include "Radio.h"
#include <math.h>

namespace {
constexpr uint16_t kTheme = 0xFC18, kPanel = 0x10A2;
int16_t signed16(uint32_t bits) {
  const uint16_t value = static_cast<uint16_t>(bits);
  return static_cast<int16_t>(value < 0x8000 ? value : static_cast<int32_t>(value) - 65536);
}
int32_t signed32(uint32_t bits) {
  return bits <= INT32_MAX ? static_cast<int32_t>(bits) : -1 - static_cast<int32_t>(UINT32_MAX - bits);
}
}
void TXMode_SensorTest::init() { page_ = selected_ = 0; pendingOk_ = false; }
void TXMode_SensorTest::exit() { pendingOk_ = false; }
bool TXMode_SensorTest::live(const RxPacket& t) const {
  return radioIsLinkFresh(LINK_TIMEOUT_MS) && t.linkOk && t.activeMode == MODE_SENSOR_TEST && t.ghostState == page_;
}
void TXMode_SensorTest::updateInput(const InputState& input, const RxPacket& t, TxPacket& packet) {
  if (input.navNewPress) {
    pendingOk_ = input.nav == NAV_OK;
    if (pendingOk_) okAt_ = millis();
    else if (input.nav != NAV_NONE) {
      const bool back = input.nav == NAV_LEFT || input.nav == NAV_UP;
      selected_ = static_cast<uint8_t>((selected_ + (back ? 3 : 1)) % 4);
      if (selected_ < SENSOR_PAGE_COUNT) page_ = selected_;
    }
    feedbackPlay(HAPTIC_TICK);
  }
  bool settings = false;
  if (pendingOk_ && millis() - okAt_ > 410) {
    pendingOk_ = false;
    settings = selected_ == 3 && live(t);
  }
  packet.mode = settings ? MODE_SETTINGS : MODE_SENSOR_TEST;
  packet.touchAmpx10 = SENSOR_TEST_SIGNATURE; packet.tuneD_GP = page_;
  packet.joyX = packet.joyY = 0; packet.buttons = 0;
}
void TXMode_SensorTest::updateDisplay(Display& display, const RxPacket& t) {
  TFT_eSprite& s = display.menuSprite;
  s.fillSprite(TFT_BLACK); s.fillRect(0, 0, 320, 27, kTheme);
  s.setTextDatum(TL_DATUM); s.setTextColor(TFT_BLACK, kTheme);
  s.drawString("SENSOR TEST", 9, 5, 2); s.drawRightString("MOTORS OFF", 311, 9, 1);
  const bool ready = live(t);
  const char* status = !radioIsLinkFresh(LINK_TIMEOUT_MS) ? "OFFLINE" : !ready ? "WAITING FOR PAGE" : "LIVE DIAGNOSTICS";
  s.setTextColor(ready ? TFT_CYAN : TFT_ORANGE, TFT_BLACK); s.drawString(status, 10, 33, 1);
  if (page_ == SENSOR_PAGE_IMU) drawImu(s, t, ready);
  else if (page_ == SENSOR_PAGE_TOF) drawTof(s, t, ready);
  else drawWheels(s, t, ready);
  const char* tabs[] = {"IMU", "ToF", "WHEELS", "SETTINGS"};
  for (uint8_t i = 0; i < 4; ++i) {
    const int x = 8 + i * 77;
    s.fillRoundRect(x, 187, 73, 22, 3, kPanel);
    s.drawRoundRect(x, 187, 73, 22, 3, selected_ == i ? TFT_WHITE : TFT_DARKGREY);
    s.setTextDatum(MC_DATUM); s.setTextColor(i == page_ ? kTheme : TFT_WHITE, kPanel);
    s.drawString(tabs[i], x + 36, 198, 1);
  }
  s.setTextDatum(TL_DATUM); display.presentContent(s);
}
void TXMode_SensorTest::drawImu(TFT_eSprite& s, const RxPacket& t, bool ready) {
  char text[64];
  const uint8_t id = ready ? static_cast<uint8_t>(t.pitchDeg) : 0;
  const bool fresh = ready && (t.lapState & SENSOR_IMU_FRESH);
  s.setTextColor(TFT_WHITE, TFT_BLACK); s.drawString(ready ? ImuModel::name(id) : "IMU --", 10, 47, 2);
  const char* config = !ImuModel::supported(id) ? "UNSUPPORTED" : (t.lapState & SENSOR_IMU_CONFIG) ? "OK" : "FAIL";
  if (ready) snprintf(text, sizeof(text), "ID %02X   I2C %02X   CONFIG %s", id, static_cast<uint8_t>(t.rollDeg), config);
  else snprintf(text, sizeof(text), "ID --   I2C --   CONFIG --");
  s.setTextColor(TFT_LIGHTGREY, TFT_BLACK); s.drawString(text, 10, 68, 1);
  s.drawString("AXIS", 10, 86, 1); s.drawString("ACCEL g", 72, 86, 1); s.drawString("GYRO d/s", 207, 86, 1);
  const int16_t accel[] = {t.ghostX, t.ghostY, t.headingDeg};
  const int16_t gyro[] = {signed16(t.ghostTimeTotal), signed16(t.ghostTimeProgress), signed16(t.lapTimeMs)};
  const char* axes[] = {"X", "Y", "Z"};
  for (uint8_t i = 0; i < 3; ++i) {
    const int y = 100 + i * 18;
    s.setTextColor(kTheme, TFT_BLACK); s.drawString(axes[i], 10, y, 2);
    s.setTextColor(TFT_WHITE, TFT_BLACK);
    if (fresh) snprintf(text, sizeof(text), "%+.3f", accel[i] / 1000.0f); else snprintf(text, sizeof(text), "--");
    s.drawString(text, 72, y, 2);
    if (fresh) snprintf(text, sizeof(text), "%+.2f", gyro[i] / 100.0f); else snprintf(text, sizeof(text), "--");
    s.drawString(text, 207, y, 2);
  }
  if (fresh) {
    const float x = accel[0] / 1000.0f, y = accel[1] / 1000.0f, z = accel[2] / 1000.0f;
    snprintf(text, sizeof(text), "NORM %.3f g    CHIP %.1f C", sqrtf(x*x + y*y + z*z), signed16(t.lapTimeMs >> 16) / 10.0f);
  } else snprintf(text, sizeof(text), "NORM --    CHIP --    NO FRESH SAMPLE");
  s.setTextColor(TFT_LIGHTGREY, TFT_BLACK); s.drawString(text, 10, 157, 1);
  const bool canProbeMag = (id == ImuModel::mpu6500 || id == ImuModel::mpu9250) && (t.lapState & SENSOR_IMU_CONFIG);
  const char* mag = !ready ? "AK8963 --" : !canProbeMag ? "AK8963 NOT PROBED" : (t.lapState & SENSOR_MAG_ID) ? "AK8963 ID 48   COMPASS NOT ENABLED" : "AK8963 NOT FOUND";
  s.drawString(mag, 10, 173, 1);
}
void TXMode_SensorTest::drawTof(TFT_eSprite& s, const RxPacket& t, bool ready) {
  s.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  s.drawString("RAY", 10, 54, 1); s.drawString("mm", 88, 54, 1);
  s.drawString("RAW", 148, 54, 1); s.drawString("QUALITY", 203, 54, 1);
  const char* names[] = {"L90", "L45", "FRONT", "R45", "R90"};
  const char* qualities[] = {"RANGE OK", "NO ECHO", "TOO CLOSE", "OPTICAL", "NO DATA"};
  const uint8_t raw[] = {static_cast<uint8_t>(t.pitchDeg), static_cast<uint8_t>(t.rollDeg), static_cast<uint8_t>(t.headingDeg), static_cast<uint8_t>(t.ghostX), static_cast<uint8_t>(t.ghostY)};
  char text[32];
  for (uint8_t i = 0; i < 5; ++i) {
    const int y = 74 + i * 20;
    const bool fresh = ready && (t.ghostTimeTotal & (1U << i));
    const uint8_t quality = (t.lapTimeMs >> (i * 3)) & 7;
    s.setTextColor(kTheme, TFT_BLACK); s.drawString(names[i], 10, y, 1);
    s.setTextColor(TFT_WHITE, TFT_BLACK);
    if (fresh && (t.ghostTimeProgress & (1U << i))) snprintf(text, sizeof(text), "%u", t.distanceMm[i]); else snprintf(text, sizeof(text), "--");
    s.drawString(text, 88, y, 1);
    if (fresh) snprintf(text, sizeof(text), "%02X", raw[i]); else snprintf(text, sizeof(text), "--");
    s.drawString(text, 148, y, 1);
    s.setTextColor(fresh && quality == 0 ? TFT_GREEN : TFT_ORANGE, TFT_BLACK);
    s.drawString(!ready ? "--" : !fresh ? "STALE" : qualities[quality < 5 ? quality : 4], 203, y, 1);
  }
  s.setTextColor(TFT_LIGHTGREY, TFT_BLACK); s.drawString("TCA CH0 / CH1 / CH2 / CH3 / CH4", 10, 175, 1);
}
void TXMode_SensorTest::drawWheels(TFT_eSprite& s, const RxPacket& t, bool ready) {
  const bool fresh = ready && (t.lapState & 4);
  const uint32_t bits[] = {t.lapTimeMs, static_cast<uint32_t>(t.ghostTimeTotal) | (static_cast<uint32_t>(t.ghostTimeProgress) << 16)};
  char text[40];
  const char* labels[] = {"LEFT CH5", "RIGHT CH6"};
  for (uint8_t i = 0; i < 2; ++i) {
    const int y = 55 + i * 37;
    s.setTextColor(kTheme, TFT_BLACK); s.drawString(labels[i], 10, y, 2);
    if (fresh) snprintf(text, sizeof(text), "%ld", static_cast<long>(signed32(bits[i]))); else snprintf(text, sizeof(text), "--");
    s.setTextColor(TFT_WHITE, TFT_BLACK); s.drawRightString(text, 309, y, 2);
    s.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    s.drawString(!ready ? "MAGNET --" : (t.lapState & (1U << i)) ? "MAGNET OK" : "MAGNET / SENSOR CHECK", 10, y + 20, 1);
  }
  s.setTextColor(TFT_LIGHTGREY, TFT_BLACK); s.drawString(fresh ? "ENCODER COUNTS LIVE" : "ENCODER COUNTS UNAVAILABLE", 10, 135, 1);
  for (uint8_t i = 0; i < 5; ++i) {
    s.fillCircle(40 + i * 60, 158, 7, ready && (t.irBits & (1U << i)) ? kTheme : kPanel);
    s.drawCircle(40 + i * 60, 158, 7, TFT_LIGHTGREY);
  }
  if (ready) snprintf(text, sizeof(text), "IR RAW %02X", t.irBits); else snprintf(text, sizeof(text), "IR RAW --");
  s.drawString(text, 10, 175, 1);
}

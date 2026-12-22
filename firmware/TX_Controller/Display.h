#pragma once
#include <TFT_eSPI.h>
#include "Config.h"
#include "Input.h"
#include "Packet.h"
#include "DirtyTiles.h"

#ifndef RADAR_POINT_DEFINED
#define RADAR_POINT_DEFINED
struct RadarPoint { int16_t x; int16_t y; };
#endif

class Display {
public:
  TFT_eSPI tft;
  // NO MORE POINTERS (Removed the *)
  TFT_eSprite menuSprite = TFT_eSprite(&tft);
  TFT_eSprite joySprite = TFT_eSprite(&tft);
  TFT_eSprite radarSprite = TFT_eSprite(&tft);
  TFT_eSprite statusSprite = TFT_eSprite(&tft);

  void invalidateRegions() {
    contentTiles_.invalidate(); statusTiles_.invalidate();
    joyTiles_.invalidate(); radarTiles_.invalidate();
  }
  void presentContent(TFT_eSprite& s) { present(contentTiles_, s, 0, 0, 320, 211); }
  void presentJoystick() { present(joyTiles_, joySprite, 8, 32, 136, 150); }
  // RC reuses the idle menu framebuffer to avoid a separate allocation.
  // Retain support for a dedicated surface without changing the screen region.
  TFT_eSprite& rcRadarSurface() { return radarSprite.getPointer() ? radarSprite : menuSprite; }
  void presentRadar() { present(radarTiles_, rcRadarSurface(), 154, 32, 166, 150); }

  // 2. CORE DISPLAY FUNCTIONS
  void begin();
  void playStartupAnimation();
  void drawSystemStatus(const InputState &input, const RxPacket &telemetry,
                        bool radioReady, bool linkFresh, bool sendOk);
  void update(const InputState &input, const RxPacket &telemetry, bool linkFresh, bool sendOk, bool &inMenu, uint8_t targetMode, uint8_t activePage, uint8_t activeBtn);
  void playTransition(bool zoomIn, uint8_t mode);
  void forceMenuRedraw();
  void forceFullRedraw();
  void notifyModeEntry();

  // 3. TOOLBOX PRIMITIVES (Moved to public so Modes can use them!)
  const char* modeName(uint8_t mode);
  uint16_t modeColor(uint8_t mode);
  uint16_t blendColor(uint16_t color, float amount);
  uint16_t distanceColor(uint16_t mm);
  void drawDottedRay(TFT_eSprite* sprite, int x0, int y0, int x1, int y1, uint16_t color);
  void catmullRom(RadarPoint p0, RadarPoint p1, RadarPoint p2, RadarPoint p3, float t, RadarPoint &out);
  void fillThickLine(TFT_eSprite *spr, int x0, int y0, int x1, int y1, int wd, uint16_t color);

private:
  DirtyTiles<320, 211> contentTiles_;
  DirtyTiles<320, 29> statusTiles_;
  DirtyTiles<136, 150> joyTiles_;
  DirtyTiles<166, 150> radarTiles_;
  template<int W, int H> void present(DirtyTiles<W, H>& tiles, TFT_eSprite& s,
      int tx, int ty, int width, int height) {
    if (s.getColorDepth() != 8 || !s.getPointer()) {
      s.pushSprite(tx, ty, 0, 0, width, height); tiles.invalidate(); return;
    }
    tiles.present(static_cast<const uint8_t*>(s.getPointer()), s.width(),
        [&](int x, int y, int w, int h) { s.pushSprite(tx + x, ty + y, x, y, w, h); });
  }
  // ONLY STATE VARIABLES LIVE HERE NOW
  InputState lastInput;
  RxPacket lastTelemetry;
  bool lastLinkFresh = false, lastSendOk = false;
  bool firstDrawFull = true;
  bool needsMenuDraw = true;
  float currentView = 1.0;
  bool freshModeEntry = false;

  void drawHeader(uint8_t mode);
  void drawMenu(uint8_t targetMode);
  void drawModeRC(const InputState &input, const RxPacket &telemetry);
  void drawPIDPage(uint8_t mode, uint8_t activeBtn, const TxPacket &tx, const RxPacket &telemetry);
  void drawModeLapTimer(uint8_t mode, uint8_t activeBtn, const RxPacket &telemetry);
  void drawModeMapTrace(uint8_t mode, const RxPacket &telemetry);
  void drawModeObstacleMap(uint8_t mode, const RxPacket &telemetry);
  void drawModeFollow(uint8_t mode, const RxPacket &telemetry);
  void drawModeGhost(uint8_t mode, uint8_t ghostBtn, const RxPacket &telemetry);
  void drawModeShape(uint8_t mode, uint8_t activeBtn, uint8_t sizeCm, const RxPacket &telemetry);
  void drawModeTouch(uint8_t mode, uint8_t ampx10, const RxPacket &telemetry);
  void drawModeHorizon(const RxPacket &telemetry);
};

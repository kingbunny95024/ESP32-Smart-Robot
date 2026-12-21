#pragma once
#include <TFT_eSPI.h>
#include "AttitudeMath.h"

// Screen LOD in flash, fixed-size view, bounded cooperative raster work.
class RobotModel {
 public:
  static constexpr int left=64,top=28,width=192,height=152;
  static constexpr int backgroundTop=27,backgroundHeight=184;
  static constexpr float scale=0.62f,centerX=160,centerY=104;
  struct Stats { uint32_t cpuUs=0,pixels=0; uint16_t vertices=0,slices=0,culled=0; };
  void begin(TFT_eSprite& sprite,Attitude::Quat attitude,const float physicalPhase[2],uint8_t ir,bool irFresh,bool fixedScene=false);
  void step();
  void cancel() { sprite_=nullptr; buffer_=nullptr; busy_=false; }
  bool busy() const { return busy_; }
  const Stats& stats() const { return stats_; }
  // Offline test helper; production uses begin/step between input updates.
  void draw(TFT_eSprite& sprite,Attitude::Quat q,const float phase[2],uint8_t ir,bool fresh);
 private:
  struct Point { float x,y,z,light; };
  struct Transform { float position[3][3],offset[3],diffuse[3],specular[3]; };
  struct Edge { float low,high,x,slope; };
  struct Raster {
    Point origin;
    Edge edges[3];
    float zx=0,zy=0,lx=0,ly=0;
    int y=0,lastY=0;
    uint8_t material=0;
    bool active=false;
  } raster_;
  static constexpr unsigned cacheSize=256;
  uint16_t depth_[width*height];
  Point cache_[cacheSize];
  uint16_t tags_[cacheSize];
  uint8_t colors_[9][32][4];
  Transform transforms_[3];
  int16_t view_[3][3];
  TFT_eSprite* sprite_=nullptr;
  uint8_t* buffer_=nullptr;
  int stride_=0;
  uint16_t face_=0;
  uint8_t ir_=0;
  bool busy_=false,irFresh_=false,paletteReady_=false;
  bool fixedScene_=false;
  Stats stats_;
  void setupTransforms(Attitude::Quat attitude,const float phase[2]);
  void setupPalette();
  Point project(Attitude::Vec point,uint8_t group=0) const;
  Point vertex(uint16_t index);
  void prepare();
  unsigned scanline();
  void span(int x0,int x1,int y,float z,float light);
  void background();
  void sceneBackground();
  void details();
  void led(Attitude::Vec center,uint8_t color);
};

// Modes are mutually exclusive; share the depth/cache workspace, not a second
// 60 KB buffer. Each mode cancels its frame on entry and exit.
RobotModel& sharedRobotModel();

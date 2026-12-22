#include "RobotModel.h"
#include "RobotMeshData.h"
#include "RobotMeshCulling.h"
#include "RobotBackdrop.h"
#include <string.h>

namespace {
uint16_t rgb565(uint8_t c) {
  const uint8_t blue[]={0,11,21,31};
  return ((c&0xE0)<<8)|((c&0xC0)<<5)|((c&0x1C)<<6)|((c&0x1C)<<3)|blue[c&3];
}
uint8_t palette(float r,float g,float b,uint8_t cell) {
  const float threshold[]={0.125f,0.625f,0.875f,0.375f};
  const int red=constrain(static_cast<int>(r*7/255+threshold[cell]),0,7);
  const int green=constrain(static_cast<int>(g*7/255+threshold[cell]),0,7);
  const int blue=constrain(static_cast<int>(b*3/255+threshold[cell]),0,3);
  return (red<<5)|(green<<2)|blue;
}
}
RobotModel& sharedRobotModel() { static RobotModel renderer; return renderer; }
void RobotModel::setupPalette() {
  if (paletteReady_) return;
  for (uint8_t m=0;m<9;++m) for (uint8_t k=0;k<32;++k) {
    const auto& c=RobotMesh::materials[m]; const float light=k*1.25f/31;
    for (uint8_t cell=0;cell<4;++cell) colors_[m][k][cell]=palette(c.r*light,c.g*light,c.b*light,cell);
  }
  paletteReady_=true;
}
void RobotModel::setupTransforms(Attitude::Quat q,const float phase[2]) {
  q=Attitude::normalized(q);
  const float r[3][3]={
    {1-2*(q.y*q.y+q.z*q.z),2*(q.x*q.y-q.w*q.z),2*(q.x*q.z+q.w*q.y)},
    {2*(q.x*q.y+q.w*q.z),1-2*(q.x*q.x+q.z*q.z),2*(q.y*q.z-q.w*q.x)},
    {2*(q.x*q.z-q.w*q.y),2*(q.y*q.z+q.w*q.x),1-2*(q.x*q.x+q.y*q.y)}
  };
  const float camera[3][3]={{0,-scale,0},{-0.573576f*scale,0,-0.819152f*scale},{-0.819152f*64,0,0.573576f*64}};
  const float light[]={-0.30f,0.40f,0.866f},shine[]={-0.56f,0.24f,0.79f};
  for (uint8_t group=0;group<3;++group) {
    auto& t=transforms_[group];
    const float angle=group && isfinite(phase[group-1]) ? phase[group-1] : 0;
    const float c=cosf(angle),s=sinf(angle);
    float rotation[3][3],translation[3]{};
    for (uint8_t i=0;i<3;++i) {
      rotation[i][0]=r[i][0]*c-r[i][2]*s;
      rotation[i][1]=r[i][1]; rotation[i][2]=r[i][0]*s+r[i][2]*c;
      if (group) translation[i]=-67.5f*r[i][0]+(group==1 ? 72.5f : -72.5f)*r[i][1]-10*r[i][2];
    }
    for (uint8_t i=0;i<3;++i) {
      t.offset[i]=(i==0 ? centerX : i==1 ? centerY : 25600);
      for (uint8_t k=0;k<3;++k) t.offset[i]+=camera[i][k]*translation[k];
      t.diffuse[i]=t.specular[i]=0;
      for (uint8_t k=0;k<3;++k) { t.diffuse[i]+=rotation[k][i]*light[k]; t.specular[i]+=rotation[k][i]*shine[k]; }
      if (fixedScene_) { t.diffuse[i]=light[i]; t.specular[i]=shine[i]; }
      for (uint8_t j=0;j<3;++j) {
        t.position[i][j]=0;
        for (uint8_t k=0;k<3;++k) t.position[i][j]+=camera[i][k]*rotation[k][j];
      }
    }
    for (uint8_t i=0;i<3;++i) view_[group][i]=static_cast<int16_t>(constrain(lroundf(t.position[2][i]*(32767.0f/64)), -32767L,32767L));
  }
}
RobotModel::Point RobotModel::project(Attitude::Vec p,uint8_t group) const {
  const auto& t=transforms_[group];
  return {t.offset[0]+t.position[0][0]*p.x+t.position[0][1]*p.y+t.position[0][2]*p.z,
    t.offset[1]+t.position[1][0]*p.x+t.position[1][1]*p.y+t.position[1][2]*p.z,
    t.offset[2]+t.position[2][0]*p.x+t.position[2][1]*p.y+t.position[2][2]*p.z,0};
}
RobotModel::Point RobotModel::vertex(uint16_t index) {
  const unsigned slot=index&(cacheSize-1);
  if (tags_[slot]==index) return cache_[slot];
  const auto& v=RobotMesh::vertices[index]; const auto& t=transforms_[v.group];
  Point p=project({v.x*0.1f,v.y*0.1f,v.z*0.1f},v.group);
  const float n[]={v.nx/127.0f,v.ny/127.0f,v.nz/127.0f};
  float diffuse=0,shine=0;
  for (uint8_t i=0;i<3;++i) { diffuse+=n[i]*t.diffuse[i]; shine+=n[i]*t.specular[i]; }
  shine=fmaxf(0,shine); shine*=shine; shine*=shine; shine*=shine;
  p.light=constrain(0.38f+0.62f*fmaxf(0,diffuse)+0.23f*shine,0.0f,1.22f)*(31/1.25f);
  cache_[slot]=p; tags_[slot]=index; ++stats_.vertices;
  return p;
}
void RobotModel::begin(TFT_eSprite& s,Attitude::Quat q,const float phase[2],uint8_t ir,bool fresh,bool fixedScene) {
  const uint32_t start=micros(); stats_={}; sprite_=&s; ir_=ir; irFresh_=fresh; fixedScene_=fixedScene;
  buffer_=s.getColorDepth()==8 && s.width()==320 && s.height()>=backgroundTop+backgroundHeight ? static_cast<uint8_t*>(s.getPointer()) : nullptr;
  stride_=s.width(); setupTransforms(q,phase); setupPalette();
  memset(depth_,0,sizeof(depth_)); memset(tags_,0xFF,sizeof(tags_));
  face_=0; raster_.active=false; busy_=true; background();
  stats_.cpuUs=micros()-start;
}
void RobotModel::background() {
  if (fixedScene_) { sceneBackground(); return; }
  static_assert(RobotBackdrop::width==320 && RobotBackdrop::height==backgroundHeight,"background dimensions");
  for (int y=0;y<backgroundHeight;++y) {
    const uint8_t* source=RobotBackdrop::pixels+y*320;
    if (buffer_) { memcpy(buffer_+(y+backgroundTop)*stride_,source,320); continue; }
    int x=0;
    while (x<320) {
      const int start=x; const uint8_t color=source[x++];
      while (x<320 && source[x]==color) ++x;
      sprite_->fillRect(start,backgroundTop+y,x-start,1,rgb565(color));
    }
  }
}
void RobotModel::sceneBackground() {
  sprite_->fillRect(0,backgroundTop,320,backgroundHeight,0x0841);
  // The table grid shares the robot's world frame. Applying inverse camera
  // rotation to both creates a moving view, not a robot tilting on a fixed floor.
  auto line=[&](Attitude::Vec a,Attitude::Vec b,uint16_t color) {
    const Point p=project(a),q=project(b);
    const uint8_t packed=((color&0xE000)>>8)|((color&0x0700)>>6)|((color&0x0018)>>3);
    const int steps=max(1,static_cast<int>(ceilf(fmaxf(fabsf(q.x-p.x),fabsf(q.y-p.y)))));
    for (int i=0;i<=steps;++i) {
      const int x=lroundf(p.x+(q.x-p.x)*i/steps),y=lroundf(p.y+(q.y-p.y)*i/steps);
      if (x>=0 && x<320 && y>=backgroundTop && y<backgroundTop+backgroundHeight) {
        if (buffer_) buffer_[y*stride_+x]=packed;
        else sprite_->fillRect(x,y,1,1,color);
      }
    }
  };
  for (int v=-160;v<=160;v+=40) {
    line({-160,static_cast<float>(v),-32},{160,static_cast<float>(v),-32},0x2945);
    line({static_cast<float>(v),-160,-32},{static_cast<float>(v),160,-32},0x2945);
  }
  line({-160,-160,-32},{160,-160,-32},0x4A69);
  line({160,-160,-32},{160,160,-32},0x4A69);
}
void RobotModel::prepare() {
  const uint16_t index=face_++;
  const auto& f=RobotMesh::triangles[index];
#ifndef ROBOT_MODEL_DISABLE_CULLING
  static_assert(sizeof(RobotMeshCulling::normals)/sizeof(RobotMeshCulling::normals[0])==RobotMesh::triangleCount,"culling metadata matches mesh");
  const auto& n=RobotMeshCulling::normals[index]; const auto& v=view_[f.group];
  // Only certified closed, consistently oriented surfaces have nonzero normals.
  // The margin keeps near-edge faces despite normal quantization.
  const int32_t facing=static_cast<int32_t>(n.x)*v[0]+static_cast<int32_t>(n.y)*v[1]+static_cast<int32_t>(n.z)*v[2];
  if (facing < -65534) { ++stats_.culled; return; }
#endif
  const Point p[]={vertex(f.a),vertex(f.b),vertex(f.c)};
  const float ax=p[1].x-p[0].x,ay=p[1].y-p[0].y,bx=p[2].x-p[0].x,by=p[2].y-p[0].y;
  const float area=ax*by-ay*bx;
  if (fabsf(area)<0.03f) return;
  const float inverse=1/area;
  raster_.origin=p[0]; raster_.material=f.material;
  raster_.zx=((p[1].z-p[0].z)*by-(p[2].z-p[0].z)*ay)*inverse;
  raster_.zy=(ax*(p[2].z-p[0].z)-bx*(p[1].z-p[0].z))*inverse;
  raster_.lx=((p[1].light-p[0].light)*by-(p[2].light-p[0].light)*ay)*inverse;
  raster_.ly=(ax*(p[2].light-p[0].light)-bx*(p[1].light-p[0].light))*inverse;
  for (uint8_t i=0;i<3;++i) {
    const Point& a=p[i]; const Point& b=p[(i+1)%3]; const float dy=b.y-a.y;
    const Point& low=a.y<b.y ? a : b;
    raster_.edges[i]={fminf(a.y,b.y),fmaxf(a.y,b.y),low.x,fabsf(dy)>0.000001f ? (b.x-a.x)/dy : 0};
  }
  raster_.y=max(top,static_cast<int>(ceilf(fminf(p[0].y,fminf(p[1].y,p[2].y))-0.5f)));
  raster_.lastY=min(top+height-1,static_cast<int>(ceilf(fmaxf(p[0].y,fmaxf(p[1].y,p[2].y))-0.5f))-1);
  raster_.active=raster_.y<=raster_.lastY;
}
void RobotModel::span(int x0,int x1,int y,float z,float light) {
  uint16_t* depth=depth_+(y-top)*width+x0-left;
  uint8_t* target=buffer_ ? buffer_+y*stride_+x0 : nullptr;
  for (int x=x0;x<=x1;++x,++depth,z+=raster_.zx,light+=raster_.lx) {
    const uint16_t encoded=static_cast<uint16_t>(constrain(z,1.0f,65535.0f));
    if (encoded<*depth) { if (target) ++target; continue; }
    *depth=encoded;
    const int shade=constrain(static_cast<int>(light+0.5f),0,31);
    const uint8_t color=colors_[raster_.material][shade][(x&1)|((y&1)<<1)];
    if (target) *target++=color;
    else sprite_->fillRect(x,y,1,1,rgb565(color));
  }
}
unsigned RobotModel::scanline() {
  const int y=raster_.y++; const float sample=y+0.5f;
  if (raster_.y>raster_.lastY) raster_.active=false;
  float low=10000,high=-10000;
  for (const auto& edge:raster_.edges) if (sample>=edge.low && sample<edge.high) {
    const float x=edge.x+(sample-edge.low)*edge.slope;
    low=fminf(low,x); high=fmaxf(high,x);
  }
  const int x0=max(left,static_cast<int>(ceilf(low-0.5f))),x1=min(left+width-1,static_cast<int>(ceilf(high-0.5f))-1);
  if (x0>x1) return 0;
  const float dx=x0+0.5f-raster_.origin.x,dy=sample-raster_.origin.y;
  span(x0,x1,y,raster_.origin.z+raster_.zx*dx+raster_.zy*dy,raster_.origin.light+raster_.lx*dx+raster_.ly*dy);
  return x1-x0+1;
}
void RobotModel::step() {
  if (!busy_ || !sprite_) return;
  const uint32_t start=micros(); unsigned faces=0,pixels=0; ++stats_.slices;
  // Yield around 2 ms, with hard work bounds if a clock is unavailable.
  while (faces<384 && pixels<16384) {
    if (!raster_.active) {
      if (face_==RobotMesh::triangleCount) { details(); busy_=false; break; }
      prepare(); ++faces;
      if (!(faces&7) && micros()-start>=2000) break;
      if (!raster_.active) continue;
    }
    pixels+=scanline();
    if (micros()-start>=2000) break;
  }
  stats_.pixels+=pixels; stats_.cpuUs+=micros()-start;
}
void RobotModel::led(Attitude::Vec center,uint8_t color) {
  const auto p=project(center);
  const int cx=lroundf(p.x),cy=lroundf(p.y);
  const uint16_t z=static_cast<uint16_t>(constrain(p.z+20,1.0f,65535.0f));
  for (int y=cy-1;y<=cy+1;++y) for (int x=cx-1;x<=cx+1;++x) {
    if (x<left || x>=left+width || y<top || y>=top+height) continue;
    auto& depth=depth_[(y-top)*width+x-left]; if (z<depth) continue;
    depth=z;
    if (buffer_) buffer_[y*stride_+x]=color; else sprite_->fillRect(x,y,1,1,rgb565(color));
  }
}
void RobotModel::details() {
  for (uint8_t i=0;i<5;++i) {
    const uint8_t color=!irFresh_ ? 0x49 : (ir_&(1U<<i)) ? 0xE0 : 0x40;
    led({59.5f,36.0f-i*18,21.0f},color);
    led({59.5f,36.0f-i*18,-28},color);
  }
}
void RobotModel::draw(TFT_eSprite& s,Attitude::Quat q,const float phase[2],uint8_t ir,bool fresh) {
  begin(s,q,phase,ir,fresh);
  while (busy()) step();
}

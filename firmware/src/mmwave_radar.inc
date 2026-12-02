// RD-03D mmWave targets on the Dragon radar (M5Stack StopWatch only).
// Included by radar_renderer.inc after line()/disc(). Screen up = sensor forward.
#ifdef BOARD_STOPWATCH
#include "rd03d.h"
static mmwave::Target mmwaveTargets[3];
static uint16_t mmwaveRange=6000;
static bool mmwaveOn=false;
struct MmwaveDot {bool on=false;int x=0,y=0;uint32_t sig=0;};
static MmwaveDot mmwaveDots[3],mmwavePrev[3];
static constexpr int MmwaveRadius360=150; // inside the radar's outer ring
static int mmwaveDotR(){return S(9);}
static dragon::RadarRect mmwaveBox(const MmwaveDot& d){return dragon::radarRect(d.x-S(14),d.y-S(14),d.x+S(46),d.y+S(14));}

// Once per frame: copy the sensor's latest targets into screen positions.
static void mmwaveFrame(){
  mmwaveOn=mmwave::enabled();mmwaveRange=mmwave::rangeMm();
  for(int i=0;i<3;++i)mmwaveDots[i]=MmwaveDot{};
  if(!mmwaveOn)return;
  mmwave::snapshot(mmwaveTargets);
  const float scale=float(S(MmwaveRadius360))/float(mmwaveRange);
  for(int i=0;i<3;++i){const auto& t=mmwaveTargets[i];if(!t.active)continue;
    const float d=sqrtf(float(t.xMm)*t.xMm+float(t.yMm)*t.yMm);if(d>mmwaveRange)continue;
    auto& m=mmwaveDots[i];m.on=true;m.x=CENTER+int(t.xMm*scale);m.y=CENTER-int(t.yMm*scale);
    m.sig=uint32_t(int(d)/100)<<2|(t.speedCms<-5?1:t.speedCms>5?2:0);}
}

// Dirty areas for partial repaints: old and new positions of every moved target.
template<class D> static void mmwaveDirty(D& dirty,bool full){
  for(int i=0;i<3;++i){auto& a=mmwavePrev[i];auto& b=mmwaveDots[i];
    const bool changed=a.on!=b.on||(b.on&&(a.x!=b.x||a.y!=b.y||a.sig!=b.sig));
    if(!full&&changed){if(a.on)dirty.add(mmwaveBox(a),SCREEN_RES);if(b.on)dirty.add(mmwaveBox(b),SCREEN_RES);}
    a=b;}
}

static void mmwaveDraw(lv_draw_ctx_t* ctx,uint32_t now){
  if(!mmwaveOn)return;
  // Sensor field of view: +/-60 degrees from straight ahead.
  const int r=S(MmwaveRadius360);const int dx=int(r*0.866f),dy=int(r*0.5f);
  line(ctx,CENTER,CENTER,CENTER-dx,CENTER-dy,0xff9a2e,1,90);line(ctx,CENTER,CENTER,CENTER+dx,CENTER-dy,0xff9a2e,1,90);
  (void)now;
  for(int i=0;i<3;++i){const auto& m=mmwaveDots[i];if(!m.on)continue;const auto& t=mmwaveTargets[i];
    const uint32_t c=t.speedCms<-5?0xff3b30:0xffb020; // red = approaching, amber = other
    disc(ctx,m.x,m.y,mmwaveDotR()+S(3),c,60);
    disc(ctx,m.x,m.y,mmwaveDotR(),0x000000);disc(ctx,m.x,m.y,mmwaveDotR()-S(2),c);
    disc(ctx,m.x-S(2),m.y-S(2),std::max(1,S(2)),0xffffff,200);
    char text[12];const float d=sqrtf(float(t.xMm)*t.xMm+float(t.yMm)*t.yMm)/1000.f;snprintf(text,sizeof text,"%.1fm",d);
    lv_draw_label_dsc_t ld;lv_draw_label_dsc_init(&ld);ld.font=F12;ld.color=color(c);
    lv_area_t a{(lv_coord_t)(m.x+S(12)),(lv_coord_t)(m.y-S(7)),(lv_coord_t)(m.x+S(46)),(lv_coord_t)(m.y+S(9))};
    lv_draw_label(ctx,&ld,&a,text,nullptr);
  }
}
#else
static inline void mmwaveFrame(){}
template<class D> static inline void mmwaveDirty(D&,bool){}
static inline void mmwaveDraw(lv_draw_ctx_t*,uint32_t){}
static inline bool mmwaveHidesRf(){return false;}
#endif
#ifdef BOARD_STOPWATCH
static inline bool mmwaveHidesRf(){return mmwave::hidesRf();}
#endif

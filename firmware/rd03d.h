#pragma once
// Ai-Thinker RD-03D 24 GHz mmWave radar on the M5Stack StopWatch Grove port.
// Real X/Y positions for up to three moving targets, drawn on the Dragon radar.
#include <stdint.h>

namespace mmwave {

enum Mode : uint8_t {Off=0,Mix=1,Only=2,ModeCount=3};

struct Target {
  bool active=false;
  int16_t xMm=0;     // left (-) / right (+)
  int16_t yMm=0;     // distance in front of the sensor
  int16_t speedCms=0;// radial speed, cm/s (- approaching)
  uint16_t resMm=0;  // distance gate resolution
};

#ifdef BOARD_STOPWATCH
void begin();               // load saved mode/range, power Grove, start UART task
Mode mode();
void setMode(Mode m);       // persists
void cycleMode();
uint16_t rangeMm();
void cycleRange();          // 3 m -> 6 m -> 8 m, persists
const char* modeLabel();    // short button caption
const char* rangeLabel();
// Copies the latest targets; returns how many are active. Targets older than
// one second are reported inactive (sensor unplugged or silent).
unsigned snapshot(Target out[3]);
uint32_t frames();          // valid frames parsed since boot
uint32_t lastFrameMs();
inline bool enabled(){return mode()!=Off;}
inline bool hidesRf(){return mode()==Only;}
#else
inline void begin(){}
inline Mode mode(){return Off;}
inline bool enabled(){return false;}
inline bool hidesRf(){return false;}
#endif

// Frame decoding, shared with host tests. Frame: AA FF 03 00, 3 x 8 bytes, 55 CC.
constexpr unsigned FrameSize=30;
inline int16_t decodeSigned(uint8_t lo,uint8_t hi){
  // RD-03D sign-magnitude: bit 15 set means positive.
  const uint16_t raw=uint16_t(lo|(hi<<8));const int16_t v=int16_t(raw&0x7fff);
  return (raw&0x8000)?v:int16_t(-v);
}
inline bool decodeFrame(const uint8_t* f,Target out[3]){
  if(f[0]!=0xAA||f[1]!=0xFF||f[2]!=0x03||f[3]!=0x00||f[28]!=0x55||f[29]!=0xCC)return false;
  for(unsigned i=0;i<3;++i){
    const uint8_t* p=f+4+i*8;bool any=false;for(unsigned k=0;k<8;++k)any|=p[k]!=0;
    out[i].active=any;out[i].xMm=decodeSigned(p[0],p[1]);out[i].yMm=decodeSigned(p[2],p[3]);
    out[i].speedCms=decodeSigned(p[4],p[5]);out[i].resMm=uint16_t(p[6]|(p[7]<<8));
    if(any&&out[i].xMm==0&&out[i].yMm==0)out[i].active=false;
  }
  return true;
}

} // namespace mmwave

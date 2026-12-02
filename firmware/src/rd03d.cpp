// Ai-Thinker RD-03D mmWave radar on the M5Stack StopWatch C152 Grove port.
#ifdef BOARD_STOPWATCH
#include "rd03d.h"
#include <Arduino.h>
#include <M5Unified.h>
#include <Preferences.h>
#include <utility>

#ifndef MMWAVE_RX_PIN
#define MMWAVE_RX_PIN 11 // Grove white  <- RD-03D TX
#endif
#ifndef MMWAVE_TX_PIN
#define MMWAVE_TX_PIN 10 // Grove yellow -> RD-03D RX
#endif

namespace mmwave {
namespace {
constexpr uint16_t Ranges[]={3000,6000,8000};
constexpr const char* RangeNames[]={"3 m","6 m","8 m"};
constexpr const char* ModeNames[]={"mmWave: OFF","mmWave: MIX","mmWave: ONLY"};
Mode currentMode=Off;uint8_t rangeIndex=1;
Target latest[3];uint32_t latestAt=0,frameCount=0;
portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;
TaskHandle_t task=nullptr;bool uartOpen=false;

void save(){Preferences p;if(p.begin("mmwave",false)){p.putUChar("mode",currentMode);p.putUChar("range",rangeIndex);p.end();}}

void sendMultiTarget(){
  // Multi-target tracking (the module boots in single-target mode).
  static const uint8_t cmd[]={0xFD,0xFC,0xFB,0xFA,0x02,0x00,0x90,0x00,0x04,0x03,0x02,0x01};
  Serial1.write(cmd,sizeof cmd);Serial1.flush();
}

int rxPin=MMWAVE_RX_PIN,txPin=MMWAVE_TX_PIN;

void reader(void*){
  uint8_t buf[FrameSize];unsigned idx=0;uint32_t configuredAt=0,openedAt=millis();unsigned tries=0;
  for(;;){
    if(currentMode==Off||!uartOpen){vTaskDelay(pdMS_TO_TICKS(200));openedAt=millis();continue;}
    const bool silent=!latestAt||millis()-latestAt>3000;
    // Wiring guard: if nothing arrives, swap RX/TX and try again, so the
    // yellow/white Grove wires work in either order.
    if(silent&&millis()-openedAt>4000){
      std::swap(rxPin,txPin);Serial1.end();Serial1.setRxBufferSize(512);Serial1.begin(256000,SERIAL_8N1,rxPin,txPin);
      openedAt=millis();configuredAt=0;idx=0;
      if(++tries<=4)Serial.printf("MMWAVE no frames; trying rx=%d tx=%d\n",rxPin,txPin);
    }
    // Ask for multi-target mode (also after a late plug-in).
    if(silent&&millis()-configuredAt>1500){configuredAt=millis();sendMultiTarget();}
    int n=Serial1.available();
    if(n<=0){vTaskDelay(pdMS_TO_TICKS(5));continue;}
    while(n-->0){
      const uint8_t b=uint8_t(Serial1.read());
      static const uint8_t head[4]={0xAA,0xFF,0x03,0x00};
      if(idx<4&&b!=head[idx]){idx=(b==0xAA)?1:0;if(idx)buf[0]=b;continue;}
      buf[idx++]=b;
      if(idx==FrameSize){
        Target t[3];
        if(decodeFrame(buf,t)){portENTER_CRITICAL(&lock);for(int i=0;i<3;++i)latest[i]=t[i];latestAt=millis();++frameCount;portEXIT_CRITICAL(&lock);}
        idx=0;
      }
    }
  }
}

void applyPower(){
  const bool on=currentMode!=Off;
  M5.Power.setExtOutput(on);
  if(on&&!uartOpen){Serial1.setRxBufferSize(512);Serial1.begin(256000,SERIAL_8N1,rxPin,txPin);uartOpen=true;}
  if(on)Serial.printf("MMWAVE on mode=%u range=%u rx=%d tx=%d\n",currentMode,Ranges[rangeIndex],rxPin,txPin);
}
} // namespace

void begin(){
  Preferences p;if(p.begin("mmwave",true)){currentMode=Mode(p.getUChar("mode",Off));rangeIndex=p.getUChar("range",1);p.end();}
  if(currentMode>=ModeCount)currentMode=Off;
  if(rangeIndex>=3)rangeIndex=1;
  applyPower();
  if(!task)xTaskCreatePinnedToCore(reader,"dd-mmwave",3072,nullptr,3,&task,0);
}
Mode mode(){return currentMode;}
void setMode(Mode m){if(m>=ModeCount)m=Off;currentMode=m;applyPower();save();}
void cycleMode(){setMode(Mode((currentMode+1)%ModeCount));M5.Power.setVibration(100);delay(40);M5.Power.setVibration(0);}
uint16_t rangeMm(){return Ranges[rangeIndex];}
void cycleRange(){rangeIndex=(rangeIndex+1)%3;save();}
const char* modeLabel(){return ModeNames[currentMode];}
const char* rangeLabel(){return RangeNames[rangeIndex];}
uint32_t frames(){return frameCount;}
uint32_t lastFrameMs(){return latestAt;}
unsigned snapshot(Target out[3]){
  portENTER_CRITICAL(&lock);for(int i=0;i<3;++i)out[i]=latest[i];const uint32_t at=latestAt;portEXIT_CRITICAL(&lock);
  unsigned n=0;const bool fresh=at&&millis()-at<1000;
  for(int i=0;i<3;++i){if(!fresh)out[i].active=false;n+=out[i].active;}
  return n;
}
} // namespace mmwave
#endif

#pragma once
#include <stdint.h>
#include "stand_controller.h"

// Independent serial channels. Only explicit commands renew each joint's lease.
class SerialJoints {
 public:
  static const uint32_t LEASE_MS=30000, SESSION_MS=120000;
  uint8_t mask=0;
  uint16_t pulse[8]={};
  uint32_t started[8]={}, renewed[8]={};
  void begin(StandController::Outputs outputs) { outputs_=outputs; }
  bool active() const { return mask!=0; }
  bool enabled(uint8_t i) const { return (mask & (1U<<i))!=0; }
  bool arm(uint8_t i,uint16_t us,uint32_t now) {
    if (i>=8 || enabled(i) || us<1400 || us>1600) return false;
    if (!outputs_.attach(i)) { stopAll(); return false; }
    mask|=1U<<i;
    if (!outputs_.write(i,us)) { stopAll(); return false; }
    pulse[i]=us; started[i]=renewed[i]=now; return true;
  }
  bool write(uint8_t i,uint16_t us,uint32_t now) {
    if (i>=8 || !enabled(i) || expired(i,now) || us<500 || us>2500 ||
        (us>pulse[i]?us-pulse[i]:pulse[i]-us)>20) return false;
    if (!outputs_.write(i,us)) { stopAll(); return false; }
    pulse[i]=us; renewed[i]=now; return true;
  }
  bool keep(uint8_t expectedMask,uint32_t now) {
    if (!mask || mask!=expectedMask) return false;
    for (uint8_t i=0;i<8;++i) if (enabled(i) && expired(i,now)) return false;
    for (uint8_t i=0;i<8;++i) if (enabled(i)) renewed[i]=now;
    return true;
  }
  bool expired(uint8_t i,uint32_t now) const {
    return static_cast<uint32_t>(now-renewed[i])>=LEASE_MS || static_cast<uint32_t>(now-started[i])>=SESSION_MS;
  }
  void stop(uint8_t i) {
    if (i>=8 || !enabled(i)) return;
    outputs_.detach(i); mask&=~(1U<<i); pulse[i]=0;
  }
  void stopAll() { for (uint8_t i=0;i<8;++i) stop(i); }
 private:
  StandController::Outputs outputs_={};
};

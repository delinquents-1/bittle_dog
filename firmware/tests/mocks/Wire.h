#pragma once
#include <cstdint>
#include <cstddef>
struct MockWire {
  uint8_t reg=0;
  unsigned writes=0;
  int remaining=0,index=0;
  bool online=true;
  uint8_t whoAmI=0x68;
  uint8_t registerValues[256] = {};
  unsigned registerWrites[256] = {};
  int failRegister=-1;
  void begin(int,int) {}
  void setClock(int) {}
  void setTimeOut(int) {}
  void beginTransmission(uint8_t) { writes=0; }
  void write(uint8_t value) {
    if(writes++==0) reg=value;
    else if(online && reg!=failRegister) { registerValues[reg]=value; ++registerWrites[reg]; }
  }
  int endTransmission(bool=true) { return online && (writes<2 || reg!=failRegister) ? 0 : 2; }
  size_t requestFrom(uint8_t,uint8_t count) { index=0; remaining=online?count:0; return remaining; }
  int available() { return remaining; }
  int read() {
    --remaining;
    int offset=index++;
    if(reg==0x75) return whoAmI;
    if(reg==0x3B && offset==4) return 0x40; // Z=16384, 1 g
    return 0;
  }
};
inline MockWire Wire;

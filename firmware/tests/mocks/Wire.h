#pragma once
#include <cstdint>
#include <cstddef>
#include <vector>
struct MockWire {
  uint8_t reg=0;
  unsigned writes=0;
  int remaining=0,index=0;
  bool online=true;
  uint8_t whoAmI=0x68;
  int16_t imuAccel[3]={0,0,16384}, imuGyro[3]={0,0,0};
  uint8_t registerValues[256] = {};
  unsigned registerWrites[256] = {};
  int failRegister=-1;
  uint8_t address=0;
  bool oledPresent=false, failOled=false, failImuRead=false;
  struct Transfer { uint8_t address; std::vector<uint8_t> bytes; };
  std::vector<uint8_t> current;
  std::vector<Transfer> transfers;
  void begin(int,int) {}
  void setClock(int) {}
  void setTimeOut(int) {}
  void beginTransmission(uint8_t addr) { address=addr; writes=0; current.clear(); }
  size_t write(uint8_t value) {
    current.push_back(value);
    if(writes++==0) reg=value;
    else if(online && address>=0x68 && address<=0x69 && reg!=failRegister) { registerValues[reg]=value; ++registerWrites[reg]; }
    return 1;
  }
  int endTransmission(bool=true) {
    if(address==0x3C || address==0x3D) {
      transfers.push_back({address,current});
      return online && oledPresent && !failOled && address==0x3C ? 0 : 2;
    }
    return online && (writes<2 || reg!=failRegister) ? 0 : 2;
  }
  size_t requestFrom(uint8_t,uint8_t count) { index=0; remaining=online && !failImuRead?count:0; return remaining; }
  int available() { return remaining; }
  int read() {
    --remaining;
    int offset=index++;
    if(reg==0x75) return whoAmI;
    if(reg==0x3B && (offset<6 || (offset>=8 && offset<14))) {
      int component=offset<6?offset:offset-8;
      uint16_t value=static_cast<uint16_t>(offset<6?imuAccel[component/2]:imuGyro[component/2]);
      return component%2 ? value&0xFF : value>>8;
    }
    return 0;
  }
};
inline MockWire Wire;

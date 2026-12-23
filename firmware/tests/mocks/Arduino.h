#pragma once
// Host-only API doubles; never used when uploading firmware.
#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <string>
#include <cstdarg>
#include <vector>
#include <utility>
#define OUTPUT 1
#define LOW 0
#define INPUT 0
#define ADC_11db 3
#define PROGMEM
#define RISING 0x01
inline uint32_t fakeAdcMv=2500;
inline uint16_t fakeAdcRaw=3100;
inline void analogReadResolution(int) {}
inline void analogSetPinAttenuation(int,int) {}
inline uint32_t analogReadMilliVolts(int) { return fakeAdcMv; }
inline uint16_t analogRead(int) { return fakeAdcRaw; }
inline uint32_t fakeMillis = 0;
inline int pwmAttachCount = 0, pwmDetachCount = 0;
inline uint32_t lastDuty = 0;
inline bool fakeAttachSuccess = true;
inline int fakeFailAttachAt=-1, fakeFailWriteAt=-1;
inline uint32_t fakeJointDuties[40]={};
inline std::vector<std::pair<uint8_t,uint32_t>> fakePulseWrites;
inline bool fakePwmAttached[40]={};
inline uint8_t fakeChannelPins[8]={};
inline void pinMode(int,int) {}
inline void digitalWrite(int,int) {}
inline uint32_t millis() { return fakeMillis; }
inline void delay(uint32_t ms) { fakeMillis += ms; }
inline bool ledcAttach(uint8_t pin,int,int) {
  ++pwmAttachCount;
  if(!fakeAttachSuccess || pin==fakeFailAttachAt) return false;
  fakePwmAttached[pin]=true;return true;
}
inline void ledcDetach(uint8_t pin) { ++pwmDetachCount;fakePwmAttached[pin]=false; }
inline bool ledcWrite(uint8_t pin,uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR == 2
  pin=fakeChannelPins[pin];
#endif
  if(pin==fakeFailWriteAt) return false;
  fakePulseWrites.push_back({pin,duty});
  lastDuty=fakeJointDuties[pin]=duty;return true;
}
inline double ledcSetup(uint8_t channel,int freq,int) { return fakeAttachSuccess && channel!=fakeFailAttachAt ? freq : 0; }
inline void ledcAttachPin(uint8_t pin,uint8_t channel) { ++pwmAttachCount;fakeChannelPins[channel]=pin;fakePwmAttached[pin]=true; }
inline void ledcDetachPin(uint8_t pin) { ++pwmDetachCount;fakePwmAttached[pin]=false; }
struct MockSerial {
  std::string input, output;
  void begin(int) {}
  int available() { return static_cast<int>(input.size()); }
  char read() { char c=input.front(); input.erase(0,1); return c; }
  void println(const char *s) { output += s; output += '\n'; }
  void printf(const char *format,...) {
    char buffer[512]; va_list args; va_start(args,format);
    vsnprintf(buffer,sizeof(buffer),format,args); va_end(args); output+=buffer;
  }
};
inline MockSerial Serial;

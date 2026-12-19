#pragma once
// Host-only API doubles; never used when uploading firmware.
#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <string>
#include <cstdarg>
#define OUTPUT 1
#define LOW 0
inline uint32_t fakeMillis = 0;
inline int pwmAttachCount = 0, pwmDetachCount = 0;
inline uint32_t lastDuty = 0;
inline bool fakeAttachSuccess = true;
inline void pinMode(int,int) {}
inline void digitalWrite(int,int) {}
inline uint32_t millis() { return fakeMillis; }
inline void delay(uint32_t ms) { fakeMillis += ms; }
inline bool ledcAttach(uint8_t,int,int) { ++pwmAttachCount; return fakeAttachSuccess; }
inline void ledcDetach(uint8_t) { ++pwmDetachCount; }
inline bool ledcWrite(uint8_t,uint32_t duty) { lastDuty=duty; return true; }
inline double ledcSetup(uint8_t,int freq,int) { return fakeAttachSuccess ? freq : 0; }
inline void ledcAttachPin(uint8_t,uint8_t) { ++pwmAttachCount; }
inline void ledcDetachPin(uint8_t) { ++pwmDetachCount; }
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

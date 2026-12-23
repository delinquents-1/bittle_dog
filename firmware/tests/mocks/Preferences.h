#pragma once
#include <cstddef>
inline float savedBatteryGain=1.0f;
inline bool preferencesAvailable=true;
class Preferences {
 public:
  bool begin(const char*,bool=false) { return preferencesAvailable; }
  float getFloat(const char*,float) { return savedBatteryGain; }
  size_t putFloat(const char*,float value) { savedBatteryGain=value; return sizeof(float); }
  void end() {}
};

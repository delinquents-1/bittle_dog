#pragma once
#include <stdint.h>
#include <math.h>

// 2S conventional Li-ion/LiPo pack. This is a reminder, never a charger/BMS.
class BatteryMonitor {
 public:
  enum State { WAITING, NO_BATTERY, INVALID, NORMAL, LOW_BATTERY, CRITICAL };
  static constexpr float DIVIDER = 3.0f; // R13=20k upper, R14=10k lower
  static constexpr float WARN_V = 7.0f, CRITICAL_V = 6.6f, HYSTERESIS_V = 0.2f;
  static const uint32_t QUALIFY_MS = 3000;

  State state = WAITING;
  float voltage = 0, adcMv = 0, gain = 1.0f;
  uint16_t rawAdc = 0;

  void sample(uint32_t now, uint32_t millivolts, uint16_t raw) {
    rawAdc = raw;
    samples_[position_] = static_cast<float>(millivolts);
    position_ = (position_ + 1) % 8;
    if (count_ < 8) ++count_;
    float sum = 0;
    for (uint8_t i = 0; i < count_; ++i) sum += samples_[i];
    adcMv = sum / count_;
    voltage = adcMv * 0.001f * DIVIDER * gain;
    if (count_ < 8) return;
    State candidate;
    if (raw >= 4090 || millivolts > 3100 || !isfinite(voltage)) candidate = INVALID;
    else if (voltage < 1.0f) candidate = NO_BATTERY;
    else if (voltage < 5.5f || voltage > 8.6f) candidate = INVALID;
    else {
      // Retain warning across small rebounds, but not across disconnect/fault.
      bool critical = voltage <= CRITICAL_V || (state == CRITICAL && voltage < CRITICAL_V + HYSTERESIS_V);
      bool low = voltage <= WARN_V || ((state == LOW_BATTERY || state == CRITICAL) && voltage < WARN_V + HYSTERESIS_V);
      candidate = critical ? CRITICAL : low ? LOW_BATTERY : NORMAL;
    }
    if (candidate != pending_) { pending_ = candidate; since_ = now; }
    if (static_cast<uint32_t>(now-since_) >= QUALIFY_MS) state = candidate;
  }

  bool calibrate(float measuredVoltage) {
    if (count_ < 8 || rawAdc >= 4090 || adcMv < 1700 || adcMv > 2900 ||
        !isfinite(measuredVoltage) || measuredVoltage < 5.5f || measuredVoltage > 8.5f) return false;
    float proposed = measuredVoltage / (adcMv * 0.001f * DIVIDER);
    if (proposed < 0.8f || proposed > 1.2f) return false;
    gain = proposed;
    restartFilter();
    return true;
  }

  void restartFilter() {
    state = pending_ = WAITING;
    count_ = position_ = 0;
    voltage = adcMv = 0;
  }

  const char *label() const {
    switch (state) {
      case NORMAL: return "NORMAL";
      case LOW_BATTERY: return "CHARGE SOON";
      case CRITICAL: return "STOP & CHARGE";
      case NO_BATTERY: return "BAT OFF / USB?";
      case INVALID: return "CHECK BAT ADC";
      default: return "CHECKING...";
    }
  }

 private:
  float samples_[8] = {};
  uint8_t count_ = 0, position_ = 0;
  State pending_ = WAITING;
  uint32_t since_ = 0;
};

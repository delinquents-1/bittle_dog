#pragma once
#include <stdint.h>

// Direct open-loop pose output. Never estimates actual joint position or speed.
class StandController {
 public:
  static const uint32_t LEASE_MS = 3000, MAX_SESSION_MS = 120000;
  enum Mode { MODE_OFF, MODE_HOLDING };
  struct Outputs {
    bool (*attach)(uint8_t);
    bool (*write)(uint8_t, uint16_t);
    void (*detach)(uint8_t);
  };
  Mode mode = MODE_OFF;
  const char *reason = "boot";
  uint16_t commanded[8] = {};
  uint32_t started = 0, lastKeep = 0;
  bool persistent = false; // Boot/reset standing does not depend on a phone connection.

  bool active() const { return mode != MODE_OFF; }
  const char *label() const { return mode==MODE_HOLDING ? "holding" : "off"; }

  bool begin(uint32_t now, const uint16_t *target, Outputs outputs, bool holdUntilStopped=false) {
    if (active()) return false; // A repeated button cannot restart or extend the session.
    for (uint8_t i=0; i<8; ++i) {
      if (target[i]<500 || target[i]>2500) {
        reason="invalid_pose"; return false;
      }
    }
    outputs_=outputs;
    for (uint8_t i=0; i<8; ++i) {
      if (!outputs_.attach(i)) { stop("pwm_attach_failed"); return false; }
      attached_ |= 1U<<i;
      if (!outputs_.write(i,target[i])) { stop("pwm_write_failed"); return false; }
      commanded[i]=target[i];
    }
    started=lastKeep=now;
    mode=MODE_HOLDING; reason="target_commanded";
    persistent=holdUntilStopped;
    return true;
  }

  bool restore(uint32_t now, const uint16_t *target, Outputs outputs) {
    if (!active()) return begin(now,target,outputs,true);
    for (uint8_t i=0;i<8;++i) if (target[i]<500 || target[i]>2500) { stop("invalid_pose"); return false; }
    // Reapply without detaching a standing robot or introducing another posture.
    for (uint8_t i=0;i<8;++i) {
      if (!outputs_.write(i,target[i])) { stop("pwm_write_failed"); return false; }
      commanded[i]=target[i];
    }
    started=lastKeep=now; persistent=true; reason="target_commanded";
    return true;
  }

  void stop(const char *why) {
    for (uint8_t i=0; i<8; ++i) if (attached_ & (1U<<i)) outputs_.detach(i);
    attached_=0; mode=MODE_OFF; reason=why; persistent=false;
  }

  // Every command rechecks expiry; a late keep cannot revive expired control.
  bool check(uint32_t now, bool stationPresent) {
    if (!active()) return false;
    if (persistent) return true;
    if (static_cast<uint32_t>(now-started)>=MAX_SESSION_MS) stop("session_timeout");
    else if (!stationPresent) stop("wifi_disconnected");
    else if (static_cast<uint32_t>(now-lastKeep)>=LEASE_MS) stop("heartbeat_timeout");
    return active();
  }

  bool keep(uint32_t now, bool stationPresent) {
    if (!check(now,stationPresent)) return false;
    lastKeep=now;
    return true;
  }

  void tick(uint32_t now, bool stationPresent) {
    check(now,stationPresent);
  }

 private:
  uint8_t attached_=0;
  Outputs outputs_={};
};

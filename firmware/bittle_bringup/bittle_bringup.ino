// ESP32-WROOM-32E / SG90S / MPU6050 or MPU6500 bench bring-up.
// Arduino-ESP32 2.x and 3.x; no third-party libraries required.
// Boot restores the CSV standing pose. Serial debugging and standing are exclusive.
#include <Arduino.h>
#include <Wire.h>
#include <esp_arduino_version.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <Preferences.h>
#include "battery_monitor.h"
#include "oled_status.h"
#include <WiFi.h>
#include <esp_system.h>
#include "stand_pose.h"
#include "stand_controller.h"
#include "serial_joints.h"
#include "panel_server.h"
#include "web_panel.h"

const uint8_t SERVO_PINS[] = {13, 23, 14, 25, 18, 26, 19, 27}; // H1..H8
const uint8_t SDA_PIN = 21, SCL_PIN = 22;
const uint32_t TIMEOUT_MS = 30000; // Manual bench work; valid control commands renew this lease.
const uint16_t MIN_US = 500, MAX_US = 2500, MAX_STEP_US = 20;
const uint16_t ARM_MIN_US = 1400, ARM_MAX_US = 1600; // First output remains near the reference.
// Explicit sweep is for a disconnected, unloaded servo shaft only.
const uint16_t SWEEP_MIN_US = 1200, SWEEP_MAX_US = 1800;
const uint16_t SWEEP_STEP_US = 5;
const uint32_t SWEEP_INTERVAL_MS = 20, SWEEP_DURATION_MS = 30000;
const uint8_t PWM_BITS = 16, PWM_CHANNEL = 0;
int activeServo = -1;
uint16_t pulseUs = 1500;
uint32_t lastControlMs = 0, lastAliveMs = 0, lastImuMs = 0;
uint8_t imuAddress = 0;
uint8_t imuWhoAmI = 0;
bool streamImu = false;
float gyroBias[3] = {0, 0, 0};
char lineBuffer[96];
size_t lineLength = 0;
bool lineOverflow = false;
bool sweeping = false;
int sweepDirection = 1;
uint32_t sweepStartedMs = 0, lastSweepMs = 0, lastSweepLogMs = 0;
const uint8_t BATTERY_PIN = 33;
BatteryMonitor battery;
StatusOled oled;
uint32_t lastBatteryMs = 0, lastDisplayMs = 0;
BatteryMonitor::State reportedBatteryState = BatteryMonitor::WAITING;
StandController stand;
SerialJoints serialJoints;
uint32_t lastJointStateMs=0;
PanelServer panel;
const char *AP_SSID="Bittle-Control", *AP_PASSWORD="Bittle2026";
bool apOnline=false;
uint32_t bootId=0, controlRevision=1, webLease=0;

bool anyServoActive() { return activeServo>=0 || stand.active() || serialJoints.active(); }

void printWebStatus() {
  Serial.printf("WEB AP online=%d,ssid=%s,ip=%s,stations=%u\n",apOnline?1:0,AP_SSID,
                WiFi.softAPIP().toString().c_str(),static_cast<unsigned>(WiFi.softAPgetStationNum()));
  panel.printDiagnostics(); // Read-only; neither enables PWM nor renews any control lease.
}

bool attachJoint(uint8_t index) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  return ledcAttach(SERVO_PINS[index],50,PWM_BITS);
#else
  if (ledcSetup(index,50,PWM_BITS)==0) return false;
  ledcAttachPin(SERVO_PINS[index],index);
  return true;
#endif
}

bool writeJoint(uint8_t index,uint16_t us) {
  uint32_t duty=static_cast<uint32_t>((static_cast<uint64_t>(us)*65535+10000)/20000);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  return ledcWrite(SERVO_PINS[index],duty);
#else
  ledcWrite(index,duty);
  return true;
#endif
}

void detachJoint(uint8_t index) {
  uint8_t pin=SERVO_PINS[index];
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcDetach(pin);
#else
  ledcDetachPin(pin);
#endif
  pinMode(pin,OUTPUT); digitalWrite(pin,LOW);
}

void invalidateWebControl() { webLease=0; ++controlRevision; }

void printJointState() {
  Serial.printf("JSTATE,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",serialJoints.mask,
    serialJoints.pulse[0],serialJoints.pulse[1],serialJoints.pulse[2],serialJoints.pulse[3],
    serialJoints.pulse[4],serialJoints.pulse[5],serialJoints.pulse[6],serialJoints.pulse[7]);
}

void updateSerialJoints() {
  uint32_t now=millis();
  for (uint8_t i=0;i<8;++i) if (serialJoints.enabled(i) && serialJoints.expired(i,now)) {
    serialJoints.stop(i);
    Serial.printf("JTIMEOUT,H%u; PWM disabled\n",i+1);
  }
}

void updateStand() {
  bool wasActive=stand.active();
  stand.tick(millis(),apOnline && WiFi.softAPgetStationNum()>0);
  if (wasActive && !stand.active()) {
    invalidateWebControl();
    Serial.printf("POSE stopped: %s; PWM disabled\n",stand.reason);
  }
}

void printBattery() {
  Serial.printf("BAT,voltage=%.3f,adc_mv=%.1f,raw=%u,gain=%.6f,state=%s\n",
                battery.voltage,battery.adcMv,battery.rawAdc,battery.gain,battery.label());
}

void initializeBattery() {
  pinMode(BATTERY_PIN,INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(BATTERY_PIN,ADC_11db);
  Preferences prefs;
  if (prefs.begin("bittle-power",true)) {
    float saved = prefs.getFloat("bat-gain",1.0f);
    if (isfinite(saved) && saved >= 0.8f && saved <= 1.2f) battery.gain=saved;
    prefs.end();
  }
}

void updateBattery() {
  uint32_t now=millis();
  if (static_cast<uint32_t>(now-lastBatteryMs) < 50) return;
  lastBatteryMs=now;
  battery.sample(now,analogReadMilliVolts(BATTERY_PIN),analogRead(BATTERY_PIN));
  if (battery.state != reportedBatteryState) {
    reportedBatteryState=battery.state;
    printBattery(); // Informational line; does not change servo output or its timeout.
  }
}

void calibrateBattery(const char *value, bool reset=false) {
  if (anyServoActive()) { Serial.println("ERR send stop before battery calibration"); return; }
  float previous=battery.gain;
  if (reset) { battery.gain=1.0f; battery.restartFilter(); }
  else {
    char *end=nullptr;
    float measured=strtof(value,&end);
    if (!value[0] || *end || !battery.calibrate(measured)) {
      Serial.println("BAT calibration rejected; wait for stable pack, use actual multimeter voltage 5.5..8.5 V");
      return;
    }
  }
  Preferences prefs;
  bool saved=false;
  if (prefs.begin("bittle-power",false)) {
    saved=prefs.putFloat("bat-gain",battery.gain) == sizeof(float);
    prefs.end();
  }
  if (!saved) {
    battery.gain=previous; battery.restartFilter();
    Serial.println("BAT calibration save failed; previous gain restored");
  } else Serial.printf("BAT gain saved=%.6f; wait 4 seconds then use battery\n",battery.gain);
}

void initializeOled() {
  if (oled.begin()) Serial.printf("OLED ready 0x%02X; %s 128x64\n",oled.address,
                                 OLED_IS_SH1106 ? "SH1106" : "SSD1306");
  else Serial.println("OLED not available; servo and IMU remain usable; use oled-init to retry");
}

uint32_t controlIdleMs() {
  return static_cast<uint32_t>(millis() - lastControlMs);
}

uint32_t controlRemainingMs() {
  if (activeServo < 0) return 0;
  uint32_t idle = controlIdleMs();
  return idle >= TIMEOUT_MS ? 0 : TIMEOUT_MS - idle;
}

void stopServo() {
  serialJoints.stopAll();
  stand.stop("serial_stop");
  invalidateWebControl();
  sweeping = false;
  if (activeServo >= 0) {
    uint8_t pin = SERVO_PINS[activeServo];
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcDetach(pin);
#else
    ledcDetachPin(pin);
#endif
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  activeServo = -1;
}

bool restoreStanding(const char *source) {
  for (uint8_t i=0;i<8;++i) if (STAND_PINS[i]!=SERVO_PINS[i]) {
    stopServo(); stand.reason="invalid_pose"; return false;
  }
  // An explicit reset takes over serial control; an existing stance is reapplied without a PWM gap.
  if (activeServo>=0 || serialJoints.active()) stopServo();
  invalidateWebControl();
  if (!stand.restore(millis(),STAND_TARGET_US,{attachJoint,writeJoint,detachJoint})) return false;
  stand.reason=source;
  Serial.printf("POSE holding: %s; standing target submitted, hold until stop; physical position unknown\n",source);
  return true;
}

void writePulseOutput(uint16_t us) {
  uint32_t duty = static_cast<uint32_t>((static_cast<uint64_t>(us) * 65535 + 10000) / 20000);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(SERVO_PINS[activeServo], duty);
#else
  ledcWrite(PWM_CHANNEL, duty);
#endif
  pulseUs = us;
}

void writePulse(uint16_t us) {
  writePulseOutput(us);
  lastControlMs = millis();
}

bool armServo(int connector, uint16_t us) {
  if (stand.active() || serialJoints.active()) {
    Serial.println("ERR other control mode active; send stop before single-servo control");
    return false;
  }
  if (activeServo >= 0) {
    Serial.println("ERR already armed; timer NOT renewed. Use pulse/keep, or stop before changing connectors");
    return false;
  }
  uint8_t pin = SERVO_PINS[connector - 1];
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  if (!ledcAttach(pin, 50, PWM_BITS)) return false;
#else
  if (ledcSetup(PWM_CHANNEL, 50, PWM_BITS) == 0) return false;
  ledcAttachPin(pin, PWM_CHANNEL);
#endif
  activeServo = connector - 1;
  writePulse(us);
  return true;
}

void startSweep(int connector) {
  if (!armServo(connector, 1500)) {
    if (activeServo < 0) Serial.println("ERR PWM initialization failed; still disabled");
    return;
  }
  sweeping = true;
  sweepDirection = 1;
  sweepStartedMs = lastSweepMs = lastSweepLogMs = millis();
  Serial.printf("Sweep started H%d: 1200..1800 us, 5 us/20 ms, max 30 s; stop cancels\n",connector);
}

void updateSweep() {
  if (!sweeping || activeServo < 0) return;
  uint32_t now = millis();
  if (static_cast<uint32_t>(now-sweepStartedMs) >= SWEEP_DURATION_MS) {
    stopServo();
    Serial.println("Sweep complete: PWM disabled");
    return;
  }
  if (static_cast<uint32_t>(now-lastSweepMs) < SWEEP_INTERVAL_MS) return;
  lastSweepMs = now;
  int next = static_cast<int>(pulseUs) + sweepDirection * SWEEP_STEP_US;
  if (next >= SWEEP_MAX_US) { next = SWEEP_MAX_US; sweepDirection = -1; }
  if (next <= SWEEP_MIN_US) { next = SWEEP_MIN_US; sweepDirection = 1; }
  // Automatic motion does not refresh the command timeout.
  writePulseOutput(static_cast<uint16_t>(next));
  if (static_cast<uint32_t>(now-lastSweepLogMs) >= 500) {
    lastSweepLogMs = now;
    Serial.printf("SWEEP,%lu,H%d,pulse_us=%u\n",static_cast<unsigned long>(now),activeServo+1,pulseUs);
  }
}

bool readRegisters(uint8_t address, uint8_t reg, uint8_t *buffer, size_t count) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  size_t received = Wire.requestFrom(address, static_cast<uint8_t>(count));
  if (received != count) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (size_t i = 0; i < count; ++i) buffer[i] = Wire.read();
  return true;
}

bool writeRegister(uint8_t address, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

void initializeImu() {
  imuAddress = 0;
  imuWhoAmI = 0;
  streamImu = false;
  const uint8_t addresses[] = {0x68, 0x69};
  for (uint8_t address : addresses) {
    uint8_t id = 0;
    if (!readRegisters(address, 0x75, &id, 1)) continue;
    Serial.printf("IMU candidate 0x%02X WHO_AM_I=0x%02X\n", address, id);
    if (id != 0x68 && id != 0x70) {
      Serial.println("Unsupported IMU identity; expected MPU6050=0x68 or MPU6500=0x70");
      continue;
    }
    // PLL clock, roughly 40 Hz filters, 100 Hz sample rate,
    // +/-250 deg/s gyro and +/-2 g accelerometer.
    if (!writeRegister(address, 0x6B, 0x01)) continue;
    delay(100);
    if (!writeRegister(address, 0x6C, 0) || !writeRegister(address, 0x1A, 0x03) || !writeRegister(address, 0x19, 9) ||
        !writeRegister(address, 0x1B, 0) || !writeRegister(address, 0x1C, 0)) continue;
    // MPU6500 has a separate accelerometer filter register. With bit 3 clear,
    // A_DLPFCFG=3 selects ~44.8 Hz; MPU6050 has no ACCEL_CONFIG2 register.
    if (id == 0x70 && !writeRegister(address, 0x1D, 0x03)) continue;
    delay(100); // Allow clock/filter startup before the first sample.
    imuAddress = address;
    imuWhoAmI = id;
    for (float &bias : gyroBias) bias = 0;
    Serial.println(id == 0x70 ? "MPU6500 ready; sensor axes only, no attitude fusion" :
                               "MPU6050 ready; sensor axes only, no attitude fusion");
    return;
  }
  Serial.println("Supported IMU not found/initialization failed; use scan and imu-init");
}

int16_t signedWord(const uint8_t *bytes) {
  return static_cast<int16_t>((static_cast<uint16_t>(bytes[0]) << 8) | bytes[1]);
}

bool readImu(float *accel, float *gyro) {
  uint8_t bytes[14];
  if (!imuAddress || !readRegisters(imuAddress, 0x3B, bytes, sizeof(bytes))) return false;
  for (int i = 0; i < 3; ++i) {
    accel[i] = signedWord(bytes + 2*i) / 16384.0f;
    gyro[i] = signedWord(bytes + 8 + 2*i) / 131.0f;
  }
  return true;
}

void updateDisplay() {
  if (!oled.online || !oled.enabled) return;
  uint32_t now=millis();
  if (!oled.busy() && static_cast<uint32_t>(now-lastDisplayMs) >= 500) {
    lastDisplayMs=now;
    oled.clear();
    char line[48];
    float accel[3], gyro[3];
    bool imuValid=readImu(accel,gyro); // Check live data, not just the startup identity.
    if (!imuAddress) snprintf(line,sizeof(line),"IMU NOT READY");
    else snprintf(line,sizeof(line),"%s %s",imuWhoAmI==0x70?"MPU6500":"MPU6050",
                  imuValid?"OK":"READ ERROR");
    oled.text(0,0,line);
    if (battery.state==BatteryMonitor::WAITING || battery.state==BatteryMonitor::NO_BATTERY ||
        battery.state==BatteryMonitor::INVALID) snprintf(line,sizeof(line),"BAT --.-- V");
    else snprintf(line,sizeof(line),"BAT %.2f V",battery.voltage);
    oled.text(0,11,line);
    oled.text(12,24,"ACC G");
    oled.text(54,24,"GYRO D/S");
    for (int i=0; i<3; ++i) {
      if (imuValid) snprintf(line,sizeof(line),"%c %+5.2f %+7.1f",'X'+i,accel[i],gyro[i]-gyroBias[i]);
      else snprintf(line,sizeof(line),"%c %5s %7s",'X'+i,"--","--");
      oled.text(0,35+i*10,line);
    }
    oled.startFrame();
  }
  oled.tick(); // One 16-byte chunk; serial/timeout processing runs between chunks.
}

void printImu() {
  float a[3], g[3];
  if (!readImu(a, g)) {
    Serial.println("ERR IMU read failed; stream disabled");
    streamImu = false;
    return;
  }
  Serial.printf("IMU,%lu,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f\n",
                static_cast<unsigned long>(millis()), a[0], a[1], a[2],
                g[0]-gyroBias[0], g[1]-gyroBias[1], g[2]-gyroBias[2]);
}

void calibrateGyro() {
  if (anyServoActive()) {
    Serial.println("ERR send stop before gyro calibration");
    return;
  }
  float sum[3] = {}, low[3] = {1e6f,1e6f,1e6f}, high[3] = {-1e6f,-1e6f,-1e6f};
  Serial.println("Keep robot still for about 2 seconds");
  delay(500);
  for (int n = 0; n < 200; ++n) {
    float a[3], g[3];
    if (!readImu(a, g)) { Serial.println("ERR calibration read failed"); return; }
    float norm = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
    if (norm < 0.85f || norm > 1.15f) { Serial.println("ERR acceleration unstable; retry still"); return; }
    for (int i = 0; i < 3; ++i) {
      sum[i] += g[i];
      if (g[i] < low[i]) low[i] = g[i];
      if (g[i] > high[i]) high[i] = g[i];
    }
    delay(10);
  }
  for (int i = 0; i < 3; ++i) {
    if (high[i] - low[i] > 2.0f || fabsf(sum[i]/200) > 10.0f) {
      Serial.println("ERR gyro moved or abnormal; retry still"); return;
    }
  }
  for (int i = 0; i < 3; ++i) gyroBias[i] = sum[i]/200;
  Serial.printf("Gyro bias deg/s: %.4f %.4f %.4f (RAM only)\n", gyroBias[0],gyroBias[1],gyroBias[2]);
}

void scanI2c() {
  Serial.println("I2C scan (SDA=21 SCL=22)");
  for (uint8_t address = 1; address < 127; ++address) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) Serial.printf("I2C 0x%02X\n", address);
  }
}

bool integerToken(const char *value, long &result) {
  if (!value || !*value) return false;
  char *end = nullptr;
  result = strtol(value, &end, 10);
  return *end == '\0';
}

void printHelp() {
  Serial.println("Commands (LF, CR or CRLF line ending; 115200 baud):");
  Serial.println("help | status | limits | scan | imu-init | imu | imu-on | imu-off | gyro-cal");
  Serial.println("battery | bat-cal VOLTS | bat-reset | oled-init | oled-on | oled-off | web-status");
  Serial.println("multi-limits | jarm ID H US | jpulse ID H US | jstop ID H | jkeep ID MASK; v8 independent serial channels");
  Serial.println("web: connect Bittle-Control, open http://192.168.4.1; serial stop disables ALL PWM");
  Serial.println("arm H US : H=1..8, US=1400..1600; REMOVE HORN/LINKAGE first");
  Serial.println("pulse US : 500..2500, max change 20 us per command; verify servo specifications and mechanical clearance");
  Serial.println("sweep H : H=1..8, unloaded servo only; auto 1200..1800 us for up to 30 s");
  Serial.println("keep : refresh 30 s PWM timeout | stop : disable PWM (NOT a power cut)");
  Serial.println("RX,t_ms,command confirms receipt; ALIVE/status/IMU do NOT refresh PWM timeout");
}

void printLimits() {
  Serial.printf("LIMITS,min_us=%u,max_us=%u,step_us=%u,arm_min_us=%u,arm_max_us=%u\n",
                MIN_US,MAX_US,MAX_STEP_US,ARM_MIN_US,ARM_MAX_US);
}

void handleCommand(char *line) {
  char *tokens[5] = {};
  int count = 0;
  for (char *p = strtok(line, " \t"); p && count < 5; p = strtok(nullptr, " \t")) tokens[count++] = p;
  if (count == 0) return;
  const char *cmd = tokens[0];
  updateSerialJoints(); // Expiry wins over delayed control/keep at the deadline.
  if (!strcmp(cmd,"jarm") || !strcmp(cmd,"jpulse") || !strcmp(cmd,"jstop") || !strcmp(cmd,"jkeep")) {
    long id=0, channel=0, value=0;
    bool arm=!strcmp(cmd,"jarm"), pulse=!strcmp(cmd,"jpulse"), stop=!strcmp(cmd,"jstop");
    if (count!=(arm||pulse?4:3) || !integerToken(tokens[1],id) || id<1 ||
        !integerToken(tokens[2],channel) || (arm||pulse ? !integerToken(tokens[3],value) : false) ||
        (arm||pulse||stop ? channel<1 || channel>8 : channel<1 || channel>255)) {
      Serial.println("ERR invalid independent-joint command"); return;
    }
    if (activeServo>=0 || stand.active()) { Serial.println("ERR other control mode active; send stop first"); return; }
    uint8_t i=static_cast<uint8_t>(channel-1);
    bool ok;
    if (arm) ok=value>=1400 && value<=1600 && serialJoints.arm(i,static_cast<uint16_t>(value),millis());
    else if (pulse) ok=value>=MIN_US && value<=MAX_US && serialJoints.write(i,static_cast<uint16_t>(value),millis());
    else if (stop) { serialJoints.stop(i); ok=true; }
    else ok=serialJoints.keep(static_cast<uint8_t>(channel),millis());
    if (!ok) { Serial.println("ERR independent-joint command rejected; lease NOT renewed"); return; }
    Serial.printf("JACK,%ld,%s,%ld,%ld,%u\n",id,arm?"arm":pulse?"pulse":stop?"stop":"keep",
                  stop||arm||pulse?channel:0,arm||pulse?value:0,serialJoints.mask);
    return;
  }
  long first = 0, second = 0;
  if (!strcmp(cmd,"stop") && count == 1) {
    stopServo(); Serial.println("PWM disabled; use physical power switch to cut servo power");
  } else if (!strcmp(cmd,"bat-cal") && count==2) {
    calibrateBattery(tokens[1]);
  } else if (!strcmp(cmd,"sweep") && count == 2 && integerToken(tokens[1],first) && first >= 1 && first <= 8) {
    startSweep(first);
  } else if (!strcmp(cmd,"arm") && count == 3 && integerToken(tokens[1],first) &&
             integerToken(tokens[2],second) && first >= 1 && first <= 8 && second >= ARM_MIN_US && second <= ARM_MAX_US) {
    if (armServo(first, second)) Serial.printf("Armed H%ld GPIO%d at %ld us; remaining_ms=%lu\n",
                                              first,SERVO_PINS[first-1],second,
                                              static_cast<unsigned long>(controlRemainingMs()));
    else if (activeServo < 0) Serial.println("ERR PWM initialization failed; still disabled");
  } else if (!strcmp(cmd,"pulse") && count == 2 && integerToken(tokens[1],first) &&
             first >= MIN_US && first <= MAX_US) {
    if (sweeping) Serial.println("ERR sweep active; send stop before manual control");
    else if (activeServo < 0) Serial.println("ERR no servo armed; send arm H US first");
    else if (labs(first-pulseUs) > MAX_STEP_US) Serial.println("ERR max change 20 us per command");
    else { writePulse(first); Serial.printf("Pulse %u us; remaining_ms=%lu\n", pulseUs,
                                           static_cast<unsigned long>(controlRemainingMs())); }
  } else if (!strcmp(cmd,"keep") && count == 1) {
    if (activeServo >= 0) { lastControlMs = millis(); Serial.printf("PWM timeout refreshed; remaining_ms=%lu\n",
                                                                  static_cast<unsigned long>(controlRemainingMs())); }
    else Serial.println("ERR no servo armed");
  } else if (count == 1) {
    if (!strcmp(cmd,"help")) printHelp();
    else if (!strcmp(cmd,"limits")) printLimits();
    else if (!strcmp(cmd,"multi-limits")) Serial.println("MULTI_LIMITS,version=1,channels=8,min_us=500,max_us=2500,step_us=20,arm_min_us=1400,arm_max_us=1600,timeout_ms=30000,session_ms=120000");
    else if (!strcmp(cmd,"status")) {
      Serial.printf("Uptime=%lu ms, active_H=%d, pulse=%u us, imu=0x%02X, WHO_AM_I=0x%02X\n",
                    static_cast<unsigned long>(millis()),activeServo+1,pulseUs,imuAddress,imuWhoAmI);
      Serial.printf("PWM timeout_ms=%lu, remaining_ms=%lu; status does NOT renew timer\n",
                    static_cast<unsigned long>(TIMEOUT_MS),static_cast<unsigned long>(controlRemainingMs()));
      Serial.printf("Sweep active=%d; fixed max duration_ms=%lu\n",sweeping?1:0,
                    static_cast<unsigned long>(SWEEP_DURATION_MS));
      printBattery();
      Serial.printf("POSE mode=%s, reason=%s; serial and web motion are exclusive\n",stand.label(),stand.reason);
      Serial.printf("OLED online=%d, enabled=%d, address=0x%02X\n",oled.online,oled.enabled,oled.address);
      printWebStatus();
      printJointState();
      for (int i = 0; i < 8; ++i) Serial.printf("H%d -> GPIO%d\n",i+1,SERVO_PINS[i]);
    } else if (!strcmp(cmd,"scan")) {
      if (anyServoActive()) Serial.println("ERR send stop before scan"); else scanI2c();
    } else if (!strcmp(cmd,"imu-init")) {
      if (anyServoActive()) Serial.println("ERR send stop before imu-init"); else initializeImu();
    } else if (!strcmp(cmd,"imu")) printImu();
    else if (!strcmp(cmd,"battery")) printBattery();
    else if (!strcmp(cmd,"web-status")) printWebStatus();
    else if (!strcmp(cmd,"bat-reset")) calibrateBattery("",true);
    else if (!strcmp(cmd,"oled-init")) {
      if (anyServoActive()) Serial.println("ERR send stop before oled-init"); else initializeOled();
    }
    else if (!strcmp(cmd,"oled-on") || !strcmp(cmd,"oled-off")) {
      bool on=!strcmp(cmd,"oled-on");
      if (!oled.setEnabled(on)) Serial.println("OLED command failed/not initialized; use oled-init");
      else Serial.println(on?"OLED display on":"OLED display off");
    }
    else if (!strcmp(cmd,"imu-on")) { streamImu = imuAddress != 0; Serial.println(streamImu ? "IMU stream enabled" : "ERR no IMU"); }
    else if (!strcmp(cmd,"imu-off")) { streamImu = false; Serial.println("IMU stream disabled"); }
    else if (!strcmp(cmd,"gyro-cal")) calibrateGyro();
    else Serial.println("ERR unknown command; use help");
  } else Serial.println("ERR invalid command/arguments; use help");
}

void panelStatus(PanelResponse &response,bool includeLease=false) {
  char voltage[24];
  if (battery.state==BatteryMonitor::WAITING || battery.state==BatteryMonitor::NO_BATTERY ||
      battery.state==BatteryMonitor::INVALID || !isfinite(battery.voltage)) strcpy(voltage,"null");
  else snprintf(voltage,sizeof(voltage),"%.3f",battery.voltage);
  char current[128];
  if (stand.active()) snprintf(current,sizeof(current),"[%u,%u,%u,%u,%u,%u,%u,%u]",
    stand.commanded[0],stand.commanded[1],stand.commanded[2],stand.commanded[3],
    stand.commanded[4],stand.commanded[5],stand.commanded[6],stand.commanded[7]);
  else strcpy(current,"null");
  uint32_t elapsed=static_cast<uint32_t>(millis()-stand.started);
  uint32_t remaining=stand.active() && !stand.persistent && elapsed<StandController::MAX_SESSION_MS ? StandController::MAX_SESSION_MS-elapsed : 0;
  snprintf(response.json,sizeof(response.json),
    "{\"boot\":%lu,\"revision\":%lu,\"mode\":\"%s\",\"reason\":\"%s\","
    "\"voltage\":%s,\"persistent\":%s,\"remaining_ms\":%lu,\"lease\":%lu,"
    "\"target\":[%u,%u,%u,%u,%u,%u,%u,%u],\"commanded\":%s}",
    static_cast<unsigned long>(bootId),static_cast<unsigned long>(controlRevision),
    activeServo>=0 || serialJoints.active()?"manual":stand.label(),stand.reason,voltage,stand.persistent?"true":"false",
    static_cast<unsigned long>(remaining),static_cast<unsigned long>(includeLease?webLease:0),
    STAND_TARGET_US[0],STAND_TARGET_US[1],STAND_TARGET_US[2],STAND_TARGET_US[3],STAND_TARGET_US[4],STAND_TARGET_US[5],STAND_TARGET_US[6],STAND_TARGET_US[7],current);
}

void panelError(PanelResponse &response,int code,const char *message) {
  response.code=code;
  snprintf(response.json,sizeof(response.json),"{\"error\":\"%s\"}",message);
}

void handlePanel(const PanelRequest &request,PanelResponse &response) {
  updateStand(); // Expiry wins over a delayed heartbeat/start arriving at the deadline.
  if (!strcmp(request.method,"GET")) {
    if (!strcmp(request.path,"/")) { response.type="text/html; charset=utf-8"; response.page=WEB_PANEL; }
    else if (!strcmp(request.path,"/api/status")) panelStatus(response);
    else panelError(response,404,"Unknown endpoint");
    return;
  }
  PanelAction action;
  if (!request.controlHeader || !action.parse(request.body())) { panelError(response,400,"Invalid control request"); return; }
  if (!strcmp(request.path,"/api/stop")) {
    stopServo(); stand.reason="user_stop";
    panelStatus(response); return;
  }
  if (action.boot!=bootId || action.revision!=controlRevision) { panelError(response,409,"Stale control request; refresh status"); return; }
  if (!strcmp(request.path,"/api/reset")) {
    if (!action.confirmed) { panelError(response,400,"Explicit reset confirmation required"); return; }
    if (!restoreStanding("reset_stand")) { panelError(response,503,"Standing reset failed; outputs disabled"); return; }
    panelStatus(response);
  } else if (!strcmp(request.path,"/api/stand")) {
    if (!action.confirmed) { panelError(response,400,"Support the body and confirm the initial motion"); return; }
    if (anyServoActive()) { panelError(response,409,"PWM is already active; stop before changing control"); return; }
    if (!apOnline || WiFi.softAPgetStationNum()==0) { panelError(response,409,"No WiFi station connected"); return; }
    for (uint8_t i=0; i<8; ++i) if (STAND_PINS[i]!=SERVO_PINS[i]) { panelError(response,503,"Pose pin mapping mismatch"); return; }
    invalidateWebControl(); // Consume this revision even if PWM setup fails.
    if (!stand.begin(millis(),STAND_TARGET_US,{attachJoint,writeJoint,detachJoint})) {
      panelError(response,503,"PWM setup failed; outputs disabled"); return;
    }
    do { webLease=esp_random(); } while (!webLease);
    Serial.println("POSE holding: target pulses submitted; physical position unknown; serial stop disables ALL PWM");
    panelStatus(response,true);
  } else if (!strcmp(request.path,"/api/keep")) {
    if (!webLease || action.lease!=webLease || !stand.keep(millis(),apOnline && WiFi.softAPgetStationNum()>0)) {
      panelError(response,409,"Control lease is invalid or expired"); return;
    }
    panelStatus(response); // Owner keeps its private lease locally; readers never receive it.
  } else panelError(response,404,"Unknown endpoint");
}

void initializeWeb() {
  do { bootId=esp_random(); } while (!bootId);
  WiFi.mode(WIFI_AP);
  IPAddress address(192,168,4,1);
  apOnline=WiFi.softAPConfig(address,address,IPAddress(255,255,255,0)) && WiFi.softAP(AP_SSID,AP_PASSWORD,1,false,2);
  if (apOnline) {
    if (panel.begin(handlePanel)) Serial.println("WEB AP Bittle-Control ready; open http://192.168.4.1; reset restores standing");
    else Serial.println("WEB HTTP listener failed; AP is available but the webpage is not; use web-status");
    printWebStatus();
  } else Serial.println("WEB AP initialization failed; serial debugging remains available");
}

void setup() {
  for (uint8_t pin : SERVO_PINS) { pinMode(pin,OUTPUT); digitalWrite(pin,LOW); }
  Serial.begin(115200);
  delay(1000);
  Serial.println("Bittle bring-up v9; AUTO STAND on boot/reset; 50 Hz; independent serial joints; pulse=500..2500 us; OLED/BAT/AP");
  serialJoints.begin({attachJoint,writeJoint,detachJoint});
  printHelp();
  Wire.begin(SDA_PIN,SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(20);
  initializeBattery();
  initializeImu();
  initializeOled();
  if (!restoreStanding("boot_stand")) Serial.println("POSE boot standing failed; PWM disabled; no automatic retry");
  initializeWeb();
}

void loop() {
  updateSerialJoints();
  updateStand();
  updateSweep();
  if (activeServo >= 0 && controlIdleMs() >= TIMEOUT_MS) {
    int connector = activeServo + 1;
    uint32_t idle = controlIdleMs();
    stopServo();
    Serial.printf("PWM timeout: disabled H%d; now_ms=%lu, last_control_ms=%lu, idle_ms=%lu. Use arm to re-enable\n",
                  connector,static_cast<unsigned long>(millis()),static_cast<unsigned long>(lastControlMs),
                  static_cast<unsigned long>(idle));
  }
  // Limit serial work per loop so malformed/continuous input cannot starve timeout.
  for (int budget = 0; budget < 64 && Serial.available(); ++budget) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      lineBuffer[lineLength] = '\0';
      if (lineOverflow) Serial.println("ERR line too long/control character; discarded");
      else if (lineLength > 0) {
        Serial.printf("RX,%lu,%s\n",static_cast<unsigned long>(millis()),lineBuffer);
        handleCommand(lineBuffer);
      }
      lineLength = 0; lineOverflow = false;
    } else if (!lineOverflow) {
      if (c < 32 || c > 126 || lineLength >= sizeof(lineBuffer)-1) lineOverflow = true;
      else lineBuffer[lineLength++] = c;
    }
  }
  uint32_t now = millis();
  updateBattery();
  if (streamImu && static_cast<uint32_t>(now-lastImuMs) >= 100) { lastImuMs=now; printImu(); }
  if (!streamImu && static_cast<uint32_t>(now-lastAliveMs) >= 2000) {
    lastAliveMs=now; Serial.printf("ALIVE,%lu,H%d,remaining_ms=%lu\n",static_cast<unsigned long>(now),activeServo+1,
                                  static_cast<unsigned long>(controlRemainingMs()));
  }
  if (apOnline) panel.tick();
  if (static_cast<uint32_t>(now-lastJointStateMs)>=2000) { lastJointStateMs=now; printJointState(); }
  updateStand();
  updateDisplay();
  delay(1);
}

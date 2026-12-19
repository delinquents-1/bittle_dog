// ESP32-WROOM-32E / SG90S / MPU6050 or MPU6500 bench bring-up.
// Arduino-ESP32 2.x and 3.x; no third-party libraries required.
// No PWM at boot. Only one connector can be enabled manually at a time.
#include <Arduino.h>
#include <Wire.h>
#include <esp_arduino_version.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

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

uint32_t controlIdleMs() {
  return static_cast<uint32_t>(millis() - lastControlMs);
}

uint32_t controlRemainingMs() {
  if (activeServo < 0) return 0;
  uint32_t idle = controlIdleMs();
  return idle >= TIMEOUT_MS ? 0 : TIMEOUT_MS - idle;
}

void stopServo() {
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
  if (activeServo >= 0) {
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
  char *tokens[4] = {};
  int count = 0;
  for (char *p = strtok(line, " \t"); p && count < 4; p = strtok(nullptr, " \t")) tokens[count++] = p;
  if (count == 0) return;
  const char *cmd = tokens[0];
  long first = 0, second = 0;
  if (!strcmp(cmd,"stop") && count == 1) {
    stopServo(); Serial.println("PWM disabled; use physical power switch to cut servo power");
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
    else if (!strcmp(cmd,"status")) {
      Serial.printf("Uptime=%lu ms, active_H=%d, pulse=%u us, imu=0x%02X, WHO_AM_I=0x%02X\n",
                    static_cast<unsigned long>(millis()),activeServo+1,pulseUs,imuAddress,imuWhoAmI);
      Serial.printf("PWM timeout_ms=%lu, remaining_ms=%lu; status does NOT renew timer\n",
                    static_cast<unsigned long>(TIMEOUT_MS),static_cast<unsigned long>(controlRemainingMs()));
      Serial.printf("Sweep active=%d; fixed max duration_ms=%lu\n",sweeping?1:0,
                    static_cast<unsigned long>(SWEEP_DURATION_MS));
      for (int i = 0; i < 8; ++i) Serial.printf("H%d -> GPIO%d\n",i+1,SERVO_PINS[i]);
    } else if (!strcmp(cmd,"scan")) {
      if (activeServo >= 0) Serial.println("ERR send stop before scan"); else scanI2c();
    } else if (!strcmp(cmd,"imu-init")) {
      if (activeServo >= 0) Serial.println("ERR send stop before imu-init"); else initializeImu();
    } else if (!strcmp(cmd,"imu")) printImu();
    else if (!strcmp(cmd,"imu-on")) { streamImu = imuAddress != 0; Serial.println(streamImu ? "IMU stream enabled" : "ERR no IMU"); }
    else if (!strcmp(cmd,"imu-off")) { streamImu = false; Serial.println("IMU stream disabled"); }
    else if (!strcmp(cmd,"gyro-cal")) calibrateGyro();
    else Serial.println("ERR unknown command; use help");
  } else Serial.println("ERR invalid command/arguments; use help");
}

void setup() {
  for (uint8_t pin : SERVO_PINS) { pinMode(pin,OUTPUT); digitalWrite(pin,LOW); }
  Serial.begin(115200);
  delay(1000);
  Serial.println("Bittle bring-up v5; PWM OFF; 50 Hz; single servo only; timeout=30 s; pulse=500..2500 us");
  printHelp();
  Wire.begin(SDA_PIN,SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(20);
  initializeImu();
}

void loop() {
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
  if (streamImu && static_cast<uint32_t>(now-lastImuMs) >= 100) { lastImuMs=now; printImu(); }
  if (!streamImu && static_cast<uint32_t>(now-lastAliveMs) >= 2000) {
    lastAliveMs=now; Serial.printf("ALIVE,%lu,H%d,remaining_ms=%lu\n",static_cast<unsigned long>(now),activeServo+1,
                                  static_cast<unsigned long>(controlRemainingMs()));
  }
  delay(1);
}

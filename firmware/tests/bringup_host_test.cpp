// Compile the real sketch against mocked APIs. No physical device is operated.
#include <cassert>
#include <cstring>
#include "../bittle_bringup/bittle_bringup.ino"

void command(const char *value) {
  char buffer[128];
  std::strcpy(buffer,value);
  handleCommand(buffer);
}

void serialCommand(const char *value) {
  Serial.input = value;
  while (Serial.available()) loop();
}

int main() {
  setup();
  assert(stand.active() && stand.persistent && pwmAttachCount==8);
  command("stop"); // Legacy single-servo tests start only after explicit all-stop.
  pwmAttachCount=pwmDetachCount=0;
  assert(activeServo == -1 && pwmAttachCount == 0);
  assert(imuAddress == 0x68);
  assert(imuWhoAmI == 0x68 && Wire.registerWrites[0x1D] == 0);
  // MPU6500 shares accel/gyro output layout but needs ACCEL_CONFIG2.
  Wire.whoAmI = 0x70;
  command("imu-init");
  assert(imuAddress == 0x68 && imuWhoAmI == 0x70);
  assert(Wire.registerWrites[0x1D] == 1 && Wire.registerValues[0x1D] == 3);
  assert(Wire.registerValues[0x1B] == 0 && Wire.registerValues[0x1C] == 0);
  Wire.failRegister = 0x1D;
  command("imu-init");
  assert(imuAddress == 0 && imuWhoAmI == 0);
  Wire.failRegister = -1;
  Wire.whoAmI = 0x71; // Not supported by this firmware; do not bypass identity checks.
  command("imu-init");
  assert(imuAddress == 0 && imuWhoAmI == 0);
  Wire.whoAmI = 0x68;
  command("imu-init");
  assert(imuWhoAmI == 0x68);
  float a[3],g[3];
  assert(readImu(a,g) && a[2]==1.0f && g[0]==0.0f);
  command("pulse 1500");
  command("arm 0 1500");
  command("arm 9 1500");
  command("arm 1 1399");
  command("arm 1 1601");
  command("arm 1 1500junk");
  command("arm 1 1500 extra");
  assert(pwmAttachCount == 0);
  command("arm 1 1500");
  assert(activeServo == 0 && pwmAttachCount == 1 && pulseUs == 1500);
  command("arm 2 1500");
  assert(activeServo == 0 && pwmAttachCount == 1);
  command("pulse 1521");
  assert(pulseUs == 1500);
  command("pulse 1520");
  assert(pulseUs == 1520 && lastDuty == 4981);
  command("pulse 1400");
  assert(pulseUs == 1520);
  // v5 accepts 500..2500 manual travel only through small successive steps.
  command("limits");
  assert(Serial.output.find("LIMITS,min_us=500,max_us=2500,step_us=20") != std::string::npos);
  for (int target=1540; target<=2500; target+=20) {
    char line[32]; snprintf(line,sizeof(line),"pulse %d",target);
    command(line);
    assert(pulseUs == target);
  }
  uint32_t beforeInvalid = lastControlMs;
  command("pulse 2501");
  assert(pulseUs == 2500 && lastControlMs == beforeInvalid);
  for (int target=2480; target>=500; target-=20) {
    char line[32]; snprintf(line,sizeof(line),"pulse %d",target);
    command(line);
    assert(pulseUs == target);
  }
  command("pulse 499");
  assert(pulseUs == 500);
  for (int target=520; target<=1500; target+=20) {
    char line[32]; snprintf(line,sizeof(line),"pulse %d",target);
    command(line);
    assert(pulseUs == target);
  }
  fakeMillis += 9000;
  command("keep");
  fakeMillis += TIMEOUT_MS - 1;
  loop();
  assert(activeServo == 0);
  fakeMillis += 1;
  loop();
  assert(activeServo == -1 && pwmDetachCount == 1);
  // Serial monitoring does not extend the control timeout.
  command("arm 8 1500");
  fakeMillis += TIMEOUT_MS;
  command("status");
  loop();
  assert(activeServo == -1);
  // Overflowed input must not execute a valid suffix as a new command.
  Serial.input = std::string(100,'x') + "arm 1 1500\n";
  while(Serial.available()) loop();
  assert(activeServo == -1);
  Serial.input = "arm 2 1500\r\n";
  loop();
  assert(activeServo == 1);
  command("stop");
  assert(activeServo == -1);
  // Exercise the real serial parser, including CR-only and CRLF input.
  serialCommand("arm 1 1500\r");
  assert(activeServo == 0);
  uint32_t started = lastControlMs;
  for (int n=0; n<5; ++n) {
    fakeMillis += 9000;
    serialCommand(n%2 ? "pulse 1500\r\n" : "pulse 1510\n");
    assert(activeServo == 0 && controlRemainingMs() >= TIMEOUT_MS-2);
  }
  assert(static_cast<uint32_t>(millis()-started) > TIMEOUT_MS);
  uint32_t beforeKeep = millis();
  serialCommand("keep\r\n");
  assert(lastControlMs >= beforeKeep);
  std::string outputBefore = Serial.output;
  serialCommand("\r\n");
  assert(Serial.output.find("ERR",outputBefore.size()) == std::string::npos);
  uint32_t previousControl = lastControlMs;
  fakeMillis += 100;
  serialCommand("arm 1 1500\n"); // Rejected commands must not extend the timeout.
  serialCommand("pulse 1600\n"); // Exceeds max step.
  serialCommand("status\n");
  assert(lastControlMs == previousControl);
  // Without any line ending, input is not a command and does not renew PWM.
  serialCommand("pulse 1500");
  assert(lastControlMs == previousControl);
  fakeMillis = previousControl + TIMEOUT_MS;
  loop();
  assert(activeServo == -1);
  serialCommand("\n");
  assert(activeServo == -1);
  assert(Serial.output.find("idle_ms=30000") != std::string::npos);
  // millis() wraps every ~49.7 days; unsigned duration arithmetic must survive.
  fakeMillis = UINT32_MAX - 10000;
  serialCommand("arm 1 1500\n");
  fakeMillis += TIMEOUT_MS - 2;
  loop();
  assert(activeServo == 0);
  fakeMillis += 1;
  loop();
  assert(activeServo == -1);
  // Explicit unloaded sweep is bounded, changes smoothly and never renews itself.
  command("sweep 0");
  command("sweep 9");
  command("sweep 1junk");
  command("sweep 1 extra");
  assert(activeServo == -1);
  serialCommand("sweep 1\n");
  assert(sweeping && activeServo == 0 && pulseUs == 1500);
  uint32_t sweepLease = lastControlMs;
  uint16_t observedMin = pulseUs, observedMax = pulseUs;
  for (int i=0; i<300; ++i) {
    uint16_t before = pulseUs;
    fakeMillis += 20;
    loop();
    assert(sweeping && activeServo == 0);
    assert(abs(static_cast<int>(pulseUs)-before) <= 5);
    assert(pulseUs >= SWEEP_MIN_US && pulseUs <= SWEEP_MAX_US);
    if (pulseUs < observedMin) observedMin = pulseUs;
    if (pulseUs > observedMax) observedMax = pulseUs;
  }
  assert(observedMin == SWEEP_MIN_US && observedMax == SWEEP_MAX_US);
  assert(lastControlMs == sweepLease);
  command("pulse 1500");
  command("sweep 2");
  assert(sweeping && activeServo == 0 && lastControlMs == sweepLease);
  command("keep"); // Even keep cannot bypass the sweep's fixed duration limit.
  fakeMillis = sweepStartedMs + SWEEP_DURATION_MS;
  loop();
  assert(!sweeping && activeServo == -1);
  assert(Serial.output.find("Sweep complete: PWM disabled") != std::string::npos);
  serialCommand("sweep 2\r\n");
  assert(sweeping && activeServo == 1);
  serialCommand("stop\r\n");
  assert(!sweeping && activeServo == -1);
  uint32_t stoppedDuty = lastDuty;
  fakeMillis += 100;
  loop();
  assert(lastDuty == stoppedDuty);
  // Sweep time also remains bounded across millis() wrap-around.
  fakeMillis = UINT32_MAX - 5000;
  command("sweep 1");
  fakeMillis += SWEEP_DURATION_MS;
  loop();
  assert(!sweeping && activeServo == -1);
  command("gyro-cal");
  assert(gyroBias[0]==0.0f && gyroBias[1]==0.0f && gyroBias[2]==0.0f);
  Wire.online = false;
  command("imu-on");
  printImu();
  assert(!streamImu);
  fakeAttachSuccess = false;
  command("arm 1 1500");
  assert(activeServo == -1);
  puts("PASS: boot standing then explicit stop; IMU; command validation; pulse limits; line endings; timeout; sweep endpoints/steps/duration/stop; millis wrap; overflow; I2C failure");
}

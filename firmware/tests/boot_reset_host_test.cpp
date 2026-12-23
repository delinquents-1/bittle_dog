// Real firmware with mocked Arduino/WiFi APIs. No physical device is operated.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include "../bittle_bringup/bittle_bringup.ino"
#define CHECK(x) do { if(!(x)) { fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x); std::exit(1); } } while(false)

void command(const char *value) { char buffer[96];strcpy(buffer,value);handleCommand(buffer); }
void off() { CHECK(!anyServoActive());for(uint8_t pin:SERVO_PINS) CHECK(!fakePwmAttached[pin]); }
void standing() {
  CHECK(stand.active() && stand.persistent && !serialJoints.active() && activeServo==-1);
  for(int i=0;i<8;++i) {
    CHECK(fakePwmAttached[SERVO_PINS[i]] && stand.commanded[i]==STAND_TARGET_US[i]);
    CHECK(fakeJointDuties[SERVO_PINS[i]]==(static_cast<uint64_t>(STAND_TARGET_US[i])*65535+10000)/20000);
  }
}
PanelResponse post(const char *path,uint32_t revision=UINT32_MAX) {
  char body[192],http[512];
  snprintf(body,sizeof(body),"boot=%lu&revision=%lu&lease=0&confirm=1",static_cast<unsigned long>(bootId),
           static_cast<unsigned long>(revision==UINT32_MAX?controlRevision:revision));
  snprintf(http,sizeof(http),"POST %s HTTP/1.1\r\nHost: 192.168.4.1\r\nX-Bittle-Control: 1\r\nContent-Length: %u\r\n\r\n%s",
           path,static_cast<unsigned>(strlen(body)),body);
  PanelRequest request;
  for(const char *p=http;*p;++p) request.feed(*p);
  PanelResponse response;handlePanel(request,response);return response;
}
int main(int argc,char **argv) {
  bool attachFailure=argc>1 && !strcmp(argv[1],"attach-fail");
  bool writeFailure=argc>1 && !strcmp(argv[1],"write-fail");
  bool noAp=argc>1 && !strcmp(argv[1],"no-ap");
  if(attachFailure) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    fakeFailAttachAt=SERVO_PINS[3];
#else
    fakeFailAttachAt=3;
#endif
  }
  if(writeFailure) fakeFailWriteAt=SERVO_PINS[3];
  WiFi.apSuccess=!noAp;WiFi.stations=0;Wire.oledPresent=true;
  setup();
  if(attachFailure || writeFailure) {
    off();CHECK(Serial.output.find("boot standing failed")!=std::string::npos);
    fakeFailAttachAt=fakeFailWriteAt=-1;
    for(int i=0;i<20;++i) { fakeMillis+=1000;loop(); }
    off(); // Never retries automatically after a failed startup.
    CHECK(restoreStanding("reset_stand"));standing();
    puts("PASS: startup partial PWM failure rollback; no retry; explicit recovery");return 0;
  }
  standing();CHECK(!strcmp(stand.reason,"boot_stand"));CHECK(pwmAttachCount==8 && fakePulseWrites.size()==8);
  CHECK(Serial.output.find("AUTO STAND on boot/reset")!=std::string::npos);
  for(int i=0;i<8;++i) CHECK(fakePulseWrites[i].first==SERVO_PINS[i]);
  CHECK(apOnline==!noAp);
  fakeMillis+=StandController::MAX_SESSION_MS+10000;loop();standing();
  fakeMillis=UINT32_MAX-100;loop();fakeMillis+=1000;loop();standing();
  PanelResponse status;panelStatus(status);
  CHECK(strstr(status.json,"\"persistent\":true"));
  CHECK(strstr(status.json,"\"remaining_ms\":0"));
  size_t writes=fakePulseWrites.size();
  int attached=pwmAttachCount,detached=pwmDetachCount;
  CHECK(post("/api/reset").code==200);standing();
  CHECK(!strcmp(stand.reason,"reset_stand"));
  CHECK(fakePulseWrites.size()==writes+8 && pwmAttachCount==attached && pwmDetachCount==detached);
  uint32_t old=controlRevision;
  CHECK(post("/api/stop").code==200);off();
  CHECK(post("/api/reset",old).code==409);off();
  for(int i=0;i<10;++i) { fakeMillis+=1000;loop(); } off();
  CHECK(post("/api/reset").code==200);standing();
  command("stop");off();command("jarm 1 1 1500");command("jarm 2 8 1500");CHECK(serialJoints.mask==129);
  CHECK(post("/api/reset").code==200);standing();
  command("jpulse 3 1 1510");standing(); // Serial adjustment must not alter standing ownership.
  command("stop");command("arm 2 1500");CHECK(activeServo==1);
  CHECK(post("/api/reset").code==200);standing();
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  fakeFailWriteAt=SERVO_PINS[4];CHECK(post("/api/reset").code==503);off();fakeFailWriteAt=-1;
  fakeMillis+=1000;loop();off();
  CHECK(post("/api/reset").code==200);standing();
#endif
  command("stop");off();
  puts("PASS: boot CSV stance; persistent offline/long hold/wrap; explicit reset reapply without detach; serial takeover; stop latch/stale reset rejection; failure recovery");
}

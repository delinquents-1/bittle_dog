// Compile the actual firmware; mock all PWM/WiFi/serial APIs. No hardware access.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "../bittle_bringup/bittle_bringup.ino"
#define CHECK(condition) do { if(!(condition)) { fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#condition); std::exit(1); } } while(false)

void command(const char *value) { char line[128]; strcpy(line,value); handleCommand(line); }
void cmd(const char *kind,int id,int n,int value=-1) {
  char line[96];
  if(value>=0) snprintf(line,sizeof(line),"%s %d %d %d",kind,id,n,value);
  else snprintf(line,sizeof(line),"%s %d %d",kind,id,n);
  command(line);
}
void off() {
  CHECK(!anyServoActive());
  for(uint8_t pin:SERVO_PINS) CHECK(!fakePwmAttached[pin]);
}
void armAll() { for(int n=1;n<=8;++n) cmd("jarm",100+n,n,1500);CHECK(serialJoints.mask==255); }

int main() {
  setup();CHECK(stand.active() && stand.persistent);command("stop");off();
  pwmAttachCount=pwmDetachCount=0;
  command("multi-limits");
  CHECK(Serial.output.find("MULTI_LIMITS,version=1,channels=8")!=std::string::npos);
  const char *invalid[]={"jarm 0 1 1500","jarm 1 0 1500","jarm 1 9 1500","jarm 1 1 1399",
    "jarm 1 1 1601","jarm 1 1 1500 extra","jarm 1 1 1500junk","jarm 1 1","jstop 1 9",
    "jkeep 1 0","jkeep 1 256","jpulse 1 1 1500"};
  for(const char *line:invalid) command(line);
  off();CHECK(pwmAttachCount==0);
  armAll();
  CHECK(Serial.output.find("JACK,108,arm,8,1500,255")!=std::string::npos);
  for(int i=0;i<8;++i) {
    CHECK(fakePwmAttached[SERVO_PINS[i]]);
    CHECK(fakeJointDuties[SERVO_PINS[i]]==(1500U*65535+10000)/20000);
  }
  uint32_t lease=serialJoints.renewed[0];
  fakeMillis+=100;
  cmd("jarm",200,1,1500); // Repeated arm never renews a lease.
  cmd("jpulse",201,1,1521);
  CHECK(serialJoints.renewed[0]==lease && serialJoints.pulse[0]==1500);
  cmd("jpulse",202,1,1520);
  CHECK(serialJoints.pulse[0]==1520 && serialJoints.pulse[1]==1500);
  uint32_t otherDuty=fakeJointDuties[SERVO_PINS[1]];
  for(int us=1540;us<=2500;us+=20) cmd("jpulse",203,1,us);
  cmd("jpulse",204,1,2501);CHECK(serialJoints.pulse[0]==2500);
  for(int us=2480;us>=500;us-=20) cmd("jpulse",205,1,us);
  cmd("jpulse",206,1,499);CHECK(serialJoints.pulse[0]==500);
  CHECK(fakeJointDuties[SERVO_PINS[1]]==otherDuty);
  cmd("jstop",207,1);
  CHECK(serialJoints.mask==254 && !fakePwmAttached[SERVO_PINS[0]]);
  CHECK(fakePwmAttached[SERVO_PINS[1]] && serialJoints.pulse[1]==1500);
  cmd("jkeep",208,255);CHECK(serialJoints.renewed[1]!=millis());
  cmd("jkeep",209,254);CHECK(serialJoints.renewed[1]==millis());
  uint32_t lastKeep=serialJoints.renewed[1];
  fakeMillis+=100;
  command("status");command("web-status");command("limits");command("multi-limits");
  CHECK(serialJoints.renewed[1]==lastKeep);
  command("arm 1 1500");command("sweep 1");command("pulse 1500");command("keep");
  CHECK(activeServo==-1 && serialJoints.mask==254);
  command("scan");command("imu-init");command("gyro-cal");command("oled-init");command("bat-reset");
  CHECK(serialJoints.mask==254);
  PanelRequest request;
  const char *start="POST /api/stand HTTP/1.1\r\nHost: 192.168.4.1\r\nX-Bittle-Control: 1\r\nContent-Length: ";
  char body[128],http[512];
  snprintf(body,sizeof(body),"boot=%lu&revision=%lu&lease=0&confirm=1",static_cast<unsigned long>(bootId),static_cast<unsigned long>(controlRevision));
  snprintf(http,sizeof(http),"%s%u\r\n\r\n%s",start,static_cast<unsigned>(strlen(body)),body);
  for(const char *p=http;*p;++p) request.feed(*p);
  PanelResponse response;handlePanel(request,response);
  CHECK(response.code==409 && serialJoints.mask==254 && !stand.active());
  command("stop");off();
  command("arm 1 1500");cmd("jarm",210,2,1500);
  CHECK(activeServo==0 && !serialJoints.active());command("stop");off();
  CHECK(stand.begin(millis(),STAND_TARGET_US,{attachJoint,writeJoint,detachJoint}));
  cmd("jarm",211,1,1500);CHECK(stand.active() && !serialJoints.active());command("stop");off();
  // Independent expiry, heartbeat must not restart timed-out channels.
  cmd("jarm",220,1,1500);uint32_t first=millis();
  fakeMillis+=5000;cmd("jarm",221,2,1500);
  fakeMillis=first+30000;cmd("jkeep",222,3);
  CHECK(serialJoints.mask==2 && !fakePwmAttached[SERVO_PINS[0]]);
  CHECK(serialJoints.renewed[1]!=millis()); // Stale expected mask rejected.
  cmd("jkeep",223,2);CHECK(serialJoints.renewed[1]==millis());
  CHECK(Serial.output.find("JTIMEOUT,H1;")!=std::string::npos);
  command("stop");off();
  cmd("jarm",230,1,1500);first=millis();
  for(int i=0;i<12;++i) { fakeMillis+=9000;cmd("jkeep",231,1); }
  fakeMillis=first+120000;cmd("jkeep",232,1);off();
  // Independent timing survives millis wrap.
  fakeMillis=UINT32_MAX-1000;cmd("jarm",240,8,1500);
  fakeMillis+=2000;cmd("jkeep",241,128);CHECK(serialJoints.mask==128);
  fakeMillis+=30000;loop();off();
  // Partial initialization/write failures stop all newly active channels.
  cmd("jarm",250,1,1500);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  fakeFailAttachAt=SERVO_PINS[1];
#else
  fakeFailAttachAt=1;
#endif
  cmd("jarm",251,2,1500);off();fakeFailAttachAt=-1;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  cmd("jarm",260,1,1500);fakeFailWriteAt=SERVO_PINS[1];
  cmd("jarm",261,2,1500);off();fakeFailWriteAt=-1;
  cmd("jarm",270,1,1500);cmd("jarm",271,2,1500);fakeFailWriteAt=SERVO_PINS[0];
  cmd("jpulse",272,1,1510);off();fakeFailWriteAt=-1;
#endif
  puts("PASS: independent eight PWM channels; per-joint stop/pulse/lease/session/wrap; limits; command acknowledgements; legacy/web exclusion; failure rollback; explicit all-stop off");
}

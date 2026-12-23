// Real sketch, simulated sockets and PWM. Never opens WiFi or a serial port.
#include <cassert>
#include <string>
#include <cstring>
#include "../bittle_bringup/bittle_bringup.ino"

// Windows CRT assertion dialogs would block unattended host verification.
#undef assert
#define assert(condition) do { if(!(condition)) { fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#condition); std::exit(1); } } while(false)

void command(const char *value) {
  char buffer[96];strcpy(buffer,value);handleCommand(buffer);
}

std::string action(bool confirm=true,uint32_t lease=0,uint32_t revision=UINT32_MAX,uint32_t boot=UINT32_MAX) {
  return "boot="+std::to_string(boot==UINT32_MAX?bootId:boot)+
    "&revision="+std::to_string(revision==UINT32_MAX?controlRevision:revision)+
    "&lease="+std::to_string(lease)+"&confirm="+(confirm?"1":"0");
}

std::string rawRequest(const char *path,const std::string &body="",bool customHeader=true) {
  return std::string(body.empty()?"GET ":"POST ")+path+" HTTP/1.1\r\nHost: 192.168.4.1\r\n"+
    (customHeader?"X-Bittle-Control: 1\r\n":"")+
    (body.empty()?"":"Content-Length: "+std::to_string(body.size())+"\r\nContent-Type: text/plain\r\n")+"\r\n"+body;
}

std::string request(const char *path,const std::string &body="",bool customHeader=true) {
  int id=panelConnect(rawRequest(path,body,customHeader));
  for(int i=0;i<100 && fakeSockets[id]->connected;++i) { panel.tick();++fakeMillis; }
  assert(!fakeSockets[id]->connected);
  return fakeSockets[id]->output;
}

void assertOff() {
  if(stand.active() || activeServo!=-1) fprintf(stderr,"mode=%s reason=%s manual=%d\n",stand.label(),stand.reason,activeServo);
  assert(!stand.active() && activeServo==-1);
  for(uint8_t pin:SERVO_PINS) assert(!fakePwmAttached[pin]);
}

void fixtureBegin() {
  command("stop");WiFi.stations=1;
  size_t writesBefore=fakePulseWrites.size();
  assert(request("/api/stand",action()).find("200 OK")!=std::string::npos);
  assert(stand.active() && webLease);
  assert(fakePulseWrites.size()==writesBefore+8);
  for(int i=0;i<8;++i) {
    const auto &output=fakePulseWrites[writesBefore+i];
    assert(output.first==SERVO_PINS[i]);
    assert(output.second==(static_cast<uint64_t>(STAND_TARGET_US[i])*65535+10000)/20000);
  } // The very first nonzero command is already the CSV endpoint, with no intermediate pose.
}

void advance(uint32_t milliseconds) { fakeMillis+=milliseconds;updateStand(); }

int main() {
  Wire.oledPresent=true;setup();
  assert(stand.active() && stand.persistent);command("stop");
  assertOff();assert(apOnline && bootId);
  assert(panel.running());
  assert(Serial.output.find("WEB HTTP listening=1,port=80")!=std::string::npos);
  assert(request("/").find("<html lang=\"zh-CN\">")!=std::string::npos);
  assert(request("/api/status").find("\"lease\":0")!=std::string::npos);
  assert(panel.diagnostics.accepted==2 && panel.diagnostics.requests==2 && panel.diagnostics.completed==2);
  assert(!strcmp(panel.diagnostics.lastPath,"/api/status") && panel.diagnostics.lastStatus==200);
  assert(request("/api/stand").find("404")!=std::string::npos);
  assertOff();
  assert(request("/api/stand",action(),false).find("400")!=std::string::npos);
  assert(request("/api/stand",action(true,0,controlRevision,bootId+1)).find("409")!=std::string::npos);
  assertOff();
  assert(request("/api/stand",action(false)).find("400")!=std::string::npos);
  command("arm 1 1500");
  assert(request("/api/stand",action()).find("409")!=std::string::npos);
  command("stop");

  fixtureBegin();
  uint32_t lease=webLease, revision=controlRevision, started=stand.started;
  assert(stand.mode==StandController::MODE_HOLDING);
  for(int i=0;i<8;++i) {
    assert(stand.commanded[i]==STAND_TARGET_US[i]);
    assert(fakeJointDuties[SERVO_PINS[i]]==(static_cast<uint64_t>(STAND_TARGET_US[i])*65535+10000)/20000);
  }
  assert(request("/api/status").find("\"lease\":0")!=std::string::npos);
  command("arm 1 1500");command("sweep 2");command("pulse 1510");command("keep");
  command("scan");command("imu-init");command("gyro-cal");command("oled-init");command("bat-cal 7.5");command("bat-reset");
  assert(stand.active() && activeServo==-1 && stand.lastKeep==started);
  assert(request("/api/keep",action(true,lease+1)).find("409")!=std::string::npos);
  assert(stand.lastKeep==started);
  uint32_t serialLeaseBefore=lastControlMs, revisionBefore=controlRevision;
  command("web-status");
  assert(stand.lastKeep==started && lastControlMs==serialLeaseBefore && controlRevision==revisionBefore);
  assert(Serial.output.find("ip=192.168.4.1,stations=1")!=std::string::npos);
  size_t writesBeforeKeep=fakePulseWrites.size();
  for(int n=0;n<24;++n) {
    advance(500);
    assert(request("/api/keep",action(true,lease)).find("200 OK")!=std::string::npos);
    for(int i=0;i<8;++i) assert(stand.commanded[i]==STAND_TARGET_US[i]);
  }
  assert(fakePulseWrites.size()==writesBeforeKeep);
  assert(stand.mode==StandController::MODE_HOLDING && stand.started==started);
  for(int i=0;i<8;++i) {
    assert(stand.commanded[i]==STAND_TARGET_US[i]);
    assert(fakeJointDuties[SERVO_PINS[i]]==(static_cast<uint64_t>(STAND_TARGET_US[i])*65535+10000)/20000);
  }
  assert(request("/api/stand",action()).find("409")!=std::string::npos);
  assert(stand.started==started);
  // Global stop invalidates even a not-yet-delivered start or old owner's keep.
  assert(request("/api/stop",action()).find("200 OK")!=std::string::npos);
  assertOff();
  assert(request("/api/stand",action(true,0,revision)).find("409")!=std::string::npos);
  assert(request("/api/keep",action(true,lease)).find("409")!=std::string::npos);
  assertOff();
  fixtureBegin();
  revision=controlRevision;
  fakeMillis=stand.lastKeep+StandController::LEASE_MS;
  assert(request("/api/keep",action(true,webLease,revision)).find("409")!=std::string::npos);
  assertOff();assert(!strcmp(stand.reason,"heartbeat_timeout"));
  fixtureBegin();WiFi.stations=0;advance(1);
  assertOff();assert(!strcmp(stand.reason,"wifi_disconnected"));
  fixtureBegin();
  fakeMillis=stand.started+StandController::MAX_SESSION_MS;
  updateStand();assertOff();assert(!strcmp(stand.reason,"session_timeout"));
  fixtureBegin();
  // Maintaining an already submitted target never substitutes an intermediate pose.
  advance(1000);
  for(int i=0;i<8;++i) assert(stand.commanded[i]==STAND_TARGET_US[i]);
  command("stop");assertOff();
  // Timer wrap-around: keep arithmetic uses unsigned elapsed durations.
  fakeMillis=UINT32_MAX-1000;fixtureBegin();advance(1500);
  assert(stand.active());
  assert(request("/api/keep",action(true,webLease)).find("200 OK")!=std::string::npos);
  advance(StandController::LEASE_MS);assertOff();
  // Failed partial attachment rolls back all previously enabled connectors.
  fakeFailAttachAt=
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    SERVO_PINS[3];
#else
    3;
#endif
  assert(!stand.begin(millis(),STAND_TARGET_US,{attachJoint,writeJoint,detachJoint}));
  assertOff();fakeFailAttachAt=-1;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  fakeFailWriteAt=SERVO_PINS[4];
  assert(!stand.begin(millis(),STAND_TARGET_US,{attachJoint,writeJoint,detachJoint}));
  assertOff();fakeFailWriteAt=-1;
#endif
  // Socket fragments/slow readers never block motion or a second client's stop.
  fixtureBegin();
  int stalled=panelConnect("POST /api/stand HTTP/1.1\r\nHost: 192.168.4.1\r\n");
  panel.tick();
  assert(request("/api/stop",action()).find("200 OK")!=std::string::npos);assertOff();
  advance(1500);panel.tick();assert(!fakeSockets[stalled]->connected);
  assert(panel.diagnostics.timeouts>0);
  int blocked=panelConnect(rawRequest("/"));fakeSockets[blocked]->blocked=true;panel.tick();
  assert(request("/api/status").find("200 OK")!=std::string::npos);
  advance(1500);panel.tick();assert(!fakeSockets[blocked]->connected);
  assert(panel.diagnostics.sendFailures==0); // EAGAIN is temporary backpressure.
  int sendFailed=panelConnect(rawRequest("/api/status"));
  fakeSockets[sendFailed]->sendError=EPIPE;panel.tick();
  assert(!fakeSockets[sendFailed]->connected);
  assert(panel.diagnostics.sendFailures==1 && panel.diagnostics.lastSendErrno==EPIPE);
  int partial=panelConnect("");
  auto bytes=rawRequest("/api/status");
  for(char c:bytes) { fakeSockets[partial]->input+=c;panel.tick(); }
  fakeSockets[partial]->maxSend=7;
  for(int i=0;i<200 && fakeSockets[partial]->connected;++i) panel.tick();
  assert(fakeSockets[partial]->output.find("200 OK")!=std::string::npos && !fakeSockets[partial]->connected);
  const char *badHeaders[]={"Content-Length: 193\r\n","Transfer-Encoding: chunked\r\n",
    "Content-Length: 1\r\nContent-Length: 1\r\n","Origin: http://example.com\r\n"};
  for(const char *header:badHeaders) {
    int id=panelConnect(std::string("POST /api/stand HTTP/1.1\r\nHost: 192.168.4.1\r\n")+header+"\r\nx");
    for(int i=0;i<20 && fakeSockets[id]->connected;++i) panel.tick();
    assert(!fakeSockets[id]->connected && fakeSockets[id]->output.empty());
  }
  assert(panel.diagnostics.invalid==4);
  PanelAction parsed;
  assert(!parsed.parse("boot=1&revision=1&lease=1&confirm=1&lease=2"));
  assert(!parsed.parse("boot=4294967296&revision=1&lease=1&confirm=1"));
  assert(!parsed.parse("boot=1&revision=1&lease=1&confirm=2"));
  assert(!parsed.parse("boot=1&revision=1&lease=-1&confirm=1"));
  assertOff();
  // Reject invalid endpoints before enabling even the first connector.
  uint16_t invalidTarget[8];memcpy(invalidTarget,STAND_TARGET_US,sizeof(invalidTarget));
  invalidTarget[7]=2501;
  int attachedBefore=pwmAttachCount;
  assert(!stand.begin(millis(),invalidTarget,{attachJoint,writeJoint,detachJoint}));
  assert(pwmAttachCount==attachedBefore);assertOff();
  fakeHttpListenSuccess=false;Serial.output.clear();initializeWeb();
  assert(apOnline && !panel.running());
  assert(Serial.output.find("WEB HTTP listener failed")!=std::string::npos);
  assert(Serial.output.find("WEB HTTP listening=0")!=std::string::npos);
  assert(Serial.output.find("ready; open")==std::string::npos);
  assertOff();
  WiFi.apSuccess=false;initializeWeb();assert(!apOnline);assertOff();
  puts("PASS: boot standing then explicit stop; leased compatibility protocol; ownership/replay/stop; direct target; serial exclusion; deadlines/wrap; rollback; socket budgets");
}

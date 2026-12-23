#pragma once
#include <WiFi.h>
#include <sys/socket.h>
#include <errno.h>
#include "web_protocol.h"

struct PanelResponse {
  int code=200;
  const char *type="application/json; charset=utf-8";
  char json[1536]={};
  const char *page=nullptr; // Immutable page in flash, otherwise send json.
};

// Incremental RX and MSG_DONTWAIT TX keep PWM/serial deadlines in the main loop.
// Two slots let stop/heartbeat proceed beside a stalled client or page download.
class PanelServer {
 public:
  typedef void (*Handler)(const PanelRequest &, PanelResponse &);
  struct Diagnostics {
    uint32_t accepted=0, requests=0, completed=0, invalid=0, timeouts=0, sendFailures=0;
    int lastSendErrno=0, lastStatus=0;
    char lastPath[64]={};
  } diagnostics;
  bool running() { return static_cast<bool>(server_); }
  bool begin(Handler handler) {
    handler_=handler; server_.begin(); server_.setNoDelay(true);
    return running();
  }
  void printDiagnostics() {
    Serial.printf("WEB HTTP listening=%d,port=80,accepted=%lu,requests=%lu,completed=%lu,invalid=%lu,timeouts=%lu,send_failures=%lu,last_errno=%d,last_status=%d,last_path=%s\n",
      running()?1:0,static_cast<unsigned long>(diagnostics.accepted),static_cast<unsigned long>(diagnostics.requests),
      static_cast<unsigned long>(diagnostics.completed),static_cast<unsigned long>(diagnostics.invalid),
      static_cast<unsigned long>(diagnostics.timeouts),static_cast<unsigned long>(diagnostics.sendFailures),
      diagnostics.lastSendErrno,diagnostics.lastStatus,diagnostics.lastPath[0]?diagnostics.lastPath:"--");
  }

  void tick() {
    for (Slot &slot:slots_) {
      if (!slot.used) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
        slot.client=server_.accept();
#else
        slot.client=server_.available();
#endif
        if (slot.client) { slot.used=true; slot.started=millis(); slot.client.setNoDelay(true); ++diagnostics.accepted; }
      }
      if (!slot.used) continue;
      if (!slot.client.connected()) { close(slot); continue; }
      if (static_cast<uint32_t>(millis()-slot.started)>=1500) { ++diagnostics.timeouts; close(slot); continue; }
      if (!slot.sending) {
        for (int budget=0; budget<256 && slot.client.available(); ++budget) {
          int c=slot.client.read();
          if (c<0) break;
          PanelRequest::Result result=slot.request.feed(static_cast<char>(c));
          if (result==PanelRequest::INVALID) { ++diagnostics.invalid; close(slot); break; }
          if (result==PanelRequest::READY) {
            ++diagnostics.requests;
            snprintf(diagnostics.lastPath,sizeof(diagnostics.lastPath),"%s",slot.request.path);
            handler_(slot.request,slot.response);
            diagnostics.lastStatus=slot.response.code;
            const char *body=slot.response.page ? slot.response.page : slot.response.json;
            slot.body=body; slot.bodySize=strlen(body);
            int length=snprintf(slot.header,sizeof(slot.header),
              "HTTP/1.1 %d %s\r\nContent-Type: %s\r\nContent-Length: %u\r\n"
              "Cache-Control: no-store\r\nConnection: close\r\nX-Content-Type-Options: nosniff\r\n"
              "Content-Security-Policy: default-src 'self'; script-src 'self' 'unsafe-inline'; style-src 'self' 'unsafe-inline'; connect-src 'self'; frame-ancestors 'none'\r\n\r\n",
              slot.response.code,slot.response.code==200?"OK":"Rejected",slot.response.type,static_cast<unsigned>(slot.bodySize));
            if (length<0 || static_cast<size_t>(length)>=sizeof(slot.header)) { close(slot); break; }
            slot.headerSize=static_cast<size_t>(length); slot.sending=true;
            break;
          }
        }
      }
      if (!slot.used || !slot.sending) continue;
      bool header=slot.sent<slot.headerSize;
      const char *bytes=header ? slot.header+slot.sent : slot.body+slot.sent-slot.headerSize;
      size_t remaining=header ? slot.headerSize-slot.sent : slot.headerSize+slot.bodySize-slot.sent;
      if (remaining>1024) remaining=1024;
      int count=::send(slot.client.fd(),bytes,remaining,MSG_DONTWAIT);
      if (count>0) {
        slot.sent+=static_cast<size_t>(count);
        if (slot.sent==slot.headerSize+slot.bodySize) { ++diagnostics.completed; close(slot); }
      } else if (count==0 || (errno!=EAGAIN && errno!=EWOULDBLOCK)) {
        ++diagnostics.sendFailures; diagnostics.lastSendErrno=count<0?errno:0;
        close(slot);
      }
    }
  }

 private:
  struct Slot {
    WiFiClient client;
    bool used=false, sending=false;
    uint32_t started=0;
    PanelRequest request;
    PanelResponse response;
    char header[640]={};
    const char *body=nullptr;
    size_t headerSize=0, bodySize=0, sent=0;
  } slots_[2];
  WiFiServer server_{80};
  Handler handler_=nullptr;
  void close(Slot &slot) { slot.client.stop(); slot=Slot{}; }
};

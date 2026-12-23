#pragma once
#include <Arduino.h>
#include <memory>
#include <vector>
#include <deque>
#define WIFI_AP 2

struct IPAddress {
  int a,b,c,d;
  IPAddress(int first,int second,int third,int fourth):a(first),b(second),c(third),d(fourth) {}
  std::string toString() const { return std::to_string(a)+"."+std::to_string(b)+"."+std::to_string(c)+"."+std::to_string(d); }
};
struct MockWiFi {
  bool apSuccess=true;
  unsigned stations=1;
  void mode(int) {}
  bool softAPConfig(IPAddress,IPAddress,IPAddress) { return apSuccess; }
  bool softAP(const char*,const char*,int,bool,int) { return apSuccess; }
  unsigned softAPgetStationNum() { return stations; }
  IPAddress softAPIP() { return IPAddress(192,168,4,1); }
};
inline MockWiFi WiFi;
struct FakeSocket {
  std::string input,output;
  bool connected=true,blocked=false;
  size_t readAt=0, maxSend=1024;
  int sendError=0;
};
inline std::vector<std::shared_ptr<FakeSocket>> fakeSockets;
inline std::deque<int> pendingSockets;
inline bool fakeHttpListenSuccess=true;
inline int panelConnect(const std::string &input) {
  auto socket=std::make_shared<FakeSocket>(); socket->input=input;
  fakeSockets.push_back(socket);
  int id=static_cast<int>(fakeSockets.size()-1); pendingSockets.push_back(id); return id;
}
class WiFiClient {
 public:
  WiFiClient()=default;
  explicit WiFiClient(int id):id_(id) {}
  explicit operator bool() const { return connected(); }
  bool connected() const { return id_>=0 && fakeSockets[id_]->connected; }
  void setNoDelay(bool) {}
  int available() const { return connected()?static_cast<int>(fakeSockets[id_]->input.size()-fakeSockets[id_]->readAt):0; }
  int read() { return available()?static_cast<unsigned char>(fakeSockets[id_]->input[fakeSockets[id_]->readAt++]):-1; }
  void stop() { if(id_>=0) fakeSockets[id_]->connected=false; }
  int fd() const { return id_; }
 private:
  int id_=-1;
};
class WiFiServer {
 public:
  explicit WiFiServer(int) {}
  void begin() { listening_=fakeHttpListenSuccess; }
  explicit operator bool() const { return listening_; }
  void setNoDelay(bool) {}
  WiFiClient accept() {
    if(!listening_ || pendingSockets.empty()) return WiFiClient{};
    int id=pendingSockets.front();pendingSockets.pop_front();return WiFiClient{id};
  }
  WiFiClient available() { return accept(); }
 private:
  bool listening_=false;
};

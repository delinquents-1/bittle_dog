#pragma once
#include <WiFi.h>
#include <errno.h>
#define MSG_DONTWAIT 64
inline int send(int fd,const void *data,size_t count,int) {
  auto &socket=*fakeSockets.at(fd);
  if(socket.sendError) { errno=socket.sendError;return -1; }
  if(socket.blocked) { errno=EAGAIN;return -1; }
  if(!socket.connected) return 0;
  if(count>socket.maxSend) count=socket.maxSend;
  socket.output.append(static_cast<const char*>(data),count);
  return static_cast<int>(count);
}

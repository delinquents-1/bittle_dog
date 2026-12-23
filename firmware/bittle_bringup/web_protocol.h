#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <ctype.h>

// Small, bounded HTTP/1.x receiver for this local panel. No streaming or uploads.
class PanelRequest {
 public:
  static const size_t HEADER_LIMIT=1536, BODY_LIMIT=192;
  enum Result { INCOMPLETE, READY, INVALID };
  char method[8]={}, path[64]={};
  bool controlHeader=false;
  const char *body() const { return buffer_+headerBytes_; }

  Result feed(char c) {
    if (result_!=INCOMPLETE) return result_;
    if (!c || used_>=sizeof(buffer_)-1) return result_=INVALID;
    buffer_[used_++]=c; buffer_[used_]=0;
    if (!headerBytes_) {
      if (used_>=4 && !memcmp(buffer_+used_-4,"\r\n\r\n",4)) {
        headerBytes_=used_;
        if (!parseHeaders()) return result_=INVALID;
      } else if (used_>=HEADER_LIMIT) return result_=INVALID;
    }
    if (headerBytes_ && used_==headerBytes_+bodyBytes_) result_=READY;
    return result_;
  }

 private:
  char buffer_[HEADER_LIMIT+BODY_LIMIT+1]={};
  size_t used_=0, headerBytes_=0, bodyBytes_=0;
  Result result_=INCOMPLETE;
  static bool equalFold(const char *a,const char *b) {
    while (*a && *b) if (tolower(static_cast<unsigned char>(*a++))!=tolower(static_cast<unsigned char>(*b++))) return false;
    return *a==*b;
  }
  bool parseHeaders() {
    char *end=strstr(buffer_,"\r\n");
    if (!end) return false;
    *end=0;
    char version[16], extra;
    if (sscanf(buffer_,"%7s %63s %15s %c",method,path,version,&extra)!=3 ||
        (strcmp(method,"GET") && strcmp(method,"POST")) ||
        (strcmp(version,"HTTP/1.1") && strcmp(version,"HTTP/1.0"))) return false;
    bool hasLength=false, hasHost=false, hasControl=false;
    for (char *line=end+2; *line && *line!='\r'; line=end+2) {
      end=strstr(line,"\r\n");
      if (!end) return false;
      *end=0;
      char *colon=strchr(line,':');
      if (!colon || line[0]==' ' || line[0]=='\t') return false;
      *colon=0;
      char *value=colon+1;
      while (*value==' ' || *value=='\t') ++value;
      char *tail=value+strlen(value);
      while (tail>value && (tail[-1]==' ' || tail[-1]=='\t')) *--tail=0;
      if (equalFold(line,"Content-Length")) {
        if (hasLength || !*value) return false;
        hasLength=true;
        for (const char *p=value; *p; ++p) {
          if (*p<'0' || *p>'9') return false;
          bodyBytes_=bodyBytes_*10+(*p-'0');
          if (bodyBytes_>BODY_LIMIT) return false;
        }
      } else if (equalFold(line,"Transfer-Encoding")) return false;
      else if (equalFold(line,"Host")) {
        if (hasHost || (strcmp(value,"192.168.4.1") && strcmp(value,"192.168.4.1:80"))) return false;
        hasHost=true;
      } else if (equalFold(line,"X-Bittle-Control")) {
        if (hasControl) return false;
        hasControl=true; controlHeader=!strcmp(value,"1");
      } else if (equalFold(line,"Origin") && strcmp(value,"http://192.168.4.1")) return false;
    }
    return hasHost && (!strcmp(method,"GET") ? bodyBytes_==0 : hasLength && bodyBytes_>0);
  }
};

struct PanelAction {
  uint32_t boot=0, revision=0, lease=0;
  bool confirmed=false;

  bool parse(const char *body) {
    // Fixed fields and digit-only values: no arbitrary pulse, pin or serial commands.
    char buffer[PanelRequest::BODY_LIMIT+1];
    size_t length=strlen(body);
    if (length>=sizeof(buffer)) return false;
    memcpy(buffer,body,length+1);
    unsigned seen=0;
    char *cursor=buffer;
    while (cursor && *cursor) {
      char *next=strchr(cursor,'&');
      if (next) *next++=0;
      char *equals=strchr(cursor,'=');
      if (!equals) return false;
      *equals++=0;
      uint32_t value=0;
      if (!*equals) return false;
      for (const char *p=equals; *p; ++p) {
        if (*p<'0' || *p>'9' || value>(UINT32_MAX-static_cast<uint32_t>(*p-'0'))/10) return false;
        value=value*10+(*p-'0');
      }
      unsigned bit;
      if (!strcmp(cursor,"boot")) { bit=1; boot=value; }
      else if (!strcmp(cursor,"revision")) { bit=2; revision=value; }
      else if (!strcmp(cursor,"lease")) { bit=4; lease=value; }
      else if (!strcmp(cursor,"confirm") && value<=1) { bit=8; confirmed=value==1; }
      else return false;
      if (seen&bit) return false;
      seen|=bit; cursor=next;
    }
    return seen==15;
  }
};

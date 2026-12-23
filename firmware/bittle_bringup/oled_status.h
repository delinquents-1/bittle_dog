#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <string.h>

// 0.96-inch 128x64 SSD1306 by default. No external display library required.
// Set true ONLY if module specifications confirm a SH1106 controller.
static const bool OLED_IS_SH1106 = false;

class StatusOled {
 public:
  uint8_t address = 0;
  bool online = false, enabled = true;
  uint8_t pixels[1024] = {};

  bool begin() {
    online = false; refreshing_ = false;
    const uint8_t candidates[] = {0x3C, 0x3D};
    address = 0;
    for (uint8_t candidate : candidates) {
      Wire.beginTransmission(candidate);
      if (Wire.endTransmission() == 0) { address = candidate; break; }
    }
    if (!address) return false;
    // Display off during initialization. Page addressing works for both types.
    const uint8_t common[] = {0xAE,0xD5,0x80,0xA8,0x3F,0xD3,0x00,0x40,0xA1,0xC8,
                             0xDA,0x12,0x81,0x7F,0xD9,0xF1,0xDB,0x40,0xA4,0xA6};
    if (!commands(common,sizeof(common))) return false;
    if (OLED_IS_SH1106) {
      const uint8_t power[] = {0xAD,0x8B};
      if (!commands(power,sizeof(power))) return false;
    } else {
      const uint8_t power[] = {0x8D,0x14,0x20,0x02};
      if (!commands(power,sizeof(power))) return false;
    }
    const uint8_t on[] = {0xAF};
    if (!commands(on,sizeof(on))) return false;
    online = enabled = true;
    clear();
    return true;
  }

  bool setEnabled(bool on) {
    if (!online) return false;
    const uint8_t cmd = on ? 0xAF : 0xAE;
    if (!commands(&cmd,1)) { online=false; refreshing_=false; return false; }
    enabled = on;
    if (!on) refreshing_ = false;
    return true;
  }

  void clear() { memset(pixels,0,sizeof(pixels)); }

  void pixel(int x, int y, bool on=true) {
    if (x < 0 || x >= 128 || y < 0 || y >= 64) return;
    uint8_t &value = pixels[x + (y/8)*128];
    if (on) value |= 1U << (y%8); else value &= ~(1U << (y%8));
  }

  void line(int x, int y, int width) {
    for (int i=0; i<width; ++i) pixel(x+i,y);
  }

  void text(int x, int y, const char *message, int scale=1) {
    // Compact fixed 5x7 uppercase glyphs. Lowercase is folded to uppercase.
    static const char symbols[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ .:-/+?%&=_";
    static const uint8_t font[][5] = {
      {0x3E,0x51,0x49,0x45,0x3E},{0,0x42,0x7F,0x40,0},{0x42,0x61,0x51,0x49,0x46},
      {0x21,0x41,0x45,0x4B,0x31},{0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},
      {0x3C,0x4A,0x49,0x49,0x30},{1,0x71,9,5,3},{0x36,0x49,0x49,0x49,0x36},{6,0x49,0x49,0x29,0x1E},
      {0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
      {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,9,9,9,1},
      {0x3E,0x41,0x49,0x49,0x7A},{0x7F,8,8,8,0x7F},{0,0x41,0x7F,0x41,0},
      {0x20,0x40,0x41,0x3F,1},{0x7F,8,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},
      {0x7F,2,0x0C,2,0x7F},{0x7F,4,8,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
      {0x7F,9,9,9,6},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,9,0x19,0x29,0x46},
      {0x46,0x49,0x49,0x49,0x31},{1,1,0x7F,1,1},{0x3F,0x40,0x40,0x40,0x3F},
      {0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},{0x63,0x14,8,0x14,0x63},
      {7,8,0x70,8,7},{0x61,0x51,0x49,0x45,0x43},
      {0,0,0,0,0},{0,0x60,0x60,0,0},{0,0x36,0x36,0,0},{8,8,8,8,8},
      {0x20,0x10,8,4,2},{8,8,0x3E,8,8},{2,1,0x51,9,6},{0x63,0x13,8,0x64,0x63},
      {0x36,0x49,0x55,0x22,0x50},{0x14,0x14,0x14,0x14,0x14},{0x40,0x40,0x40,0x40,0x40}
    };
    static_assert(sizeof(font)/sizeof(font[0]) == sizeof(symbols)-1, "Font table mismatch");
    while (*message && x < 128) {
      char c = *message++;
      if (c>='a' && c<='z') c -= 'a'-'A';
      const char *found = strchr(symbols,c);
      unsigned index = found ? static_cast<unsigned>(found-symbols) : static_cast<unsigned>(strchr(symbols,'?')-symbols);
      for (int col=0; col<5; ++col)
        for (int row=0; row<7; ++row)
          if (font[index][col] & (1U<<row))
            for (int dx=0; dx<scale; ++dx)
              for (int dy=0; dy<scale; ++dy) pixel(x+col*scale+dx,y+row*scale+dy);
      x += 6*scale;
    }
  }

  bool busy() const { return refreshing_; }

  void startFrame() {
    if (online && enabled && !refreshing_) { refreshing_=true; page_=0; column_=0; needsAddress_=true; }
  }

  // Only ONE short I2C transfer per loop. Do not redraw pixels during refresh.
  void tick() {
    if (!refreshing_ || !online || !enabled) return;
    bool ok;
    if (needsAddress_) {
      uint8_t offset = OLED_IS_SH1106 ? 2 : 0;
      const uint8_t position[] = {static_cast<uint8_t>(0xB0+page_),static_cast<uint8_t>(offset),0x10};
      ok=commands(position,sizeof(position));
      needsAddress_=false;
    } else {
      Wire.beginTransmission(address);
      bool complete=Wire.write(static_cast<uint8_t>(0x40)) == 1;
      for (uint8_t i=0; i<16; ++i) complete = (Wire.write(pixels[page_*128+column_+i]) == 1) && complete;
      ok=Wire.endTransmission() == 0 && complete;
      column_ += 16;
      if (column_ == 128) {
        column_=0; ++page_; needsAddress_=true;
        if (page_ == 8) refreshing_=false;
      }
    }
    if (!ok) { online=false; refreshing_=false; Serial.println("OLED transfer failed; display disabled, use oled-init to retry"); }
  }

 private:
  bool refreshing_ = false, needsAddress_ = true;
  uint8_t page_ = 0;
  uint16_t column_ = 0;
  bool commands(const uint8_t *data, size_t count) {
    Wire.beginTransmission(address);
    bool complete=Wire.write(static_cast<uint8_t>(0)) == 1;
    for (size_t i=0; i<count; ++i) complete=(Wire.write(data[i]) == 1) && complete;
    return Wire.endTransmission() == 0 && complete;
  }
};

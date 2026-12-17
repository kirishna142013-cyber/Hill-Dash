// Minimal host-side stand-in for Adafruit_SSD1306 (preview tool only).
// Stores pixels in the same 128x64 page format as the real library.
#pragma once
#include <stdint.h>
#include <stdio.h>
#include "Adafruit_GFX.h"

#define SSD1306_BLACK 0
#define SSD1306_WHITE 1
#define SSD1306_SWITCHCAPVCC 0x02
#define SSD1306_EXTERNALVCC 0x01

class Adafruit_SSD1306 : public Adafruit_GFX {
public:
  Adafruit_SSD1306(uint8_t w, uint8_t h, void* twi = nullptr, int8_t rst = -1,
                   uint32_t clkDuring = 400000UL, uint32_t clkAfter = 100000UL)
      : Adafruit_GFX(w, h) {
    (void)twi; (void)rst; (void)clkDuring; (void)clkAfter;
    memset(buf, 0, sizeof(buf));
  }
  bool begin(uint8_t vcc = SSD1306_SWITCHCAPVCC, uint8_t addr = 0, bool reset = true,
             bool periph = true) {
    (void)vcc; (void)addr; (void)reset; (void)periph;
    return true;
  }
  void display(void) {}
  void clearDisplay(void) { memset(buf, 0, sizeof(buf)); }
  void invertDisplay(bool) {}
  void dim(bool) {}
  void setContrast(uint8_t) {}
  uint8_t* getBuffer(void) { return buf; }
  void drawPixel(int16_t x, int16_t y, uint16_t color) override {
    if (x < 0 || x >= 128 || y < 0 || y >= 64) return;
    uint8_t m = (uint8_t)(1u << (y & 7));
    uint8_t& b = buf[(y >> 3) * 128 + x];
    if (color) b |= m; else b &= (uint8_t)~m;
  }
  bool pixel(int16_t x, int16_t y) const {
    if (x < 0 || x >= 128 || y < 0 || y >= 64) return false;
    return (buf[(y >> 3) * 128 + x] >> (y & 7)) & 1;
  }
  // Save as a 24-bit BMP (uncompressed, bottom-up) scaled up for inspection.
  bool saveBmp(const char* path, int scale = 4) const {
    const int W = 128 * scale, H = 64 * scale, bpr = (W * 3 + 3) & ~3;
    const int dataSize = bpr * H;
    FILE* f = fopen(path, "wb");
    if (!f) return false;
    uint8_t hdr[54] = {0};
    hdr[0] = 'B'; hdr[1] = 'M';
    uint32_t fileSize = 54 + dataSize;
    memcpy(hdr + 2, &fileSize, 4);
    uint32_t off = 54; memcpy(hdr + 10, &off, 4);
    uint32_t hs = 40; memcpy(hdr + 14, &hs, 4);
    int32_t w = W, h = H; memcpy(hdr + 18, &w, 4); memcpy(hdr + 22, &h, 4);
    uint16_t planes = 1, bpp = 24; memcpy(hdr + 26, &planes, 2); memcpy(hdr + 28, &bpp, 2);
    memcpy(hdr + 34, &dataSize, 4);
    fwrite(hdr, 1, 54, f);
    uint8_t* row = new uint8_t[bpr];
    for (int py = H - 1; py >= 0; py--) {
      memset(row, 0, bpr);
      for (int px = 0; px < W; px++) {
        int sx = px / scale, sy = py / scale;
        // Border around the glass so the 128x64 bounds are visible.
        bool border = (sx == 0 || sy == 0 || sx == 127 || sy == 63);
        bool on = pixel(sx, sy);
        // OLED look: lit pixel = warm white, unlit = near-black with a faint blue tint.
        uint8_t b = on ? 235 : (border ? 52 : 14);
        uint8_t g = on ? 245 : (border ? 44 : 16);
        uint8_t r = on ? 255 : (border ? 60 : 22);
        row[px * 3 + 0] = b; row[px * 3 + 1] = g; row[px * 3 + 2] = r;
      }
      fwrite(row, 1, bpr, f);
    }
    delete[] row;
    fclose(f);
    return true;
  }

  uint8_t buf[1024];
};

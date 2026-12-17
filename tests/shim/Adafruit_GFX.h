// Minimal host-side stand-in for Adafruit_GFX, used only by the desktop
// preview tool. Implements the subset of the API that render.cpp uses,
// matching the real library's classic 5x7 font and text metrics.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include "font5x7.h"

#define BLACK 0
#define WHITE 1

class Adafruit_GFX {
public:
  Adafruit_GFX(int16_t w, int16_t h)
      : _width(w), _height(h), cursor_x(0), cursor_y(0), textcolor(WHITE),
        textbgcolor(BLACK), textsize_x(1), textsize_y(1), wrap(true) {}
  virtual ~Adafruit_GFX() {}

  int16_t width() const { return _width; }
  int16_t height() const { return _height; }
  void setTextSize(uint8_t s) { textsize_x = textsize_y = (s ? s : 1); }
  void setTextColor(uint16_t c) { textcolor = textbgcolor = c; }
  void setTextColor(uint16_t c, uint16_t bg) { textcolor = c; textbgcolor = bg; }
  void setCursor(int16_t x, int16_t y) { cursor_x = x; cursor_y = y; }
  int16_t getCursorX() const { return cursor_x; }
  int16_t getCursorY() const { return cursor_y; }
  void setWrap(bool w) { wrap = w; }
  void startWrite(void) {}
  void endWrite(void) {}

  virtual void drawPixel(int16_t x, int16_t y, uint16_t color) = 0;

  virtual void fillScreen(uint16_t color) {
    for (int16_t y = 0; y < _height; y++)
      for (int16_t x = 0; x < _width; x++) drawPixel(x, y, color);
  }

  virtual void drawFastVLine(int16_t x, int16_t y, int16_t h, uint16_t color) {
    for (int16_t yy = y; yy < y + h; yy++) drawPixel(x, yy, color);
  }
  virtual void drawFastHLine(int16_t x, int16_t y, int16_t w, uint16_t color) {
    for (int16_t xx = x; xx < x + w; xx++) drawPixel(xx, y, color);
  }

  void fillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) {
    if (w <= 0 || h <= 0) return;
    for (int16_t xx = x; xx < x + w; xx++)
      for (int16_t yy = y; yy < y + h; yy++) drawPixel(xx, yy, color);
  }

  void drawRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) {
    if (w <= 0 || h <= 0) return;
    drawFastHLine(x, y, w, color);
    drawFastHLine(x, y + h - 1, w, color);
    drawFastVLine(x, y, h, color);
    drawFastVLine(x + w - 1, y, h, color);
  }

  void drawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t color) {
    int16_t dx = (x1 >= x0) ? (x1 - x0) : (x0 - x1);
    int16_t dy = (y1 >= y0) ? (y1 - y0) : (y0 - y1);
    int16_t sx = (x0 < x1) ? 1 : -1;
    int16_t sy = (y0 < y1) ? 1 : -1;
    int16_t err = dx - dy;
    for (;;) {
      drawPixel(x0, y0, color);
      if (x0 == x1 && y0 == y1) break;
      int16_t e2 = 2 * err;
      if (e2 > -dy) { err -= dy; x0 += sx; }
      if (e2 < dx) { err += dx; y0 += sy; }
    }
  }

  void drawCircle(int16_t x0, int16_t y0, int16_t r, uint16_t color) {
    int16_t f = 1 - r, ddx = 1, ddy = -2 * r, x = 0, y = r;
    drawPixel(x0, y0 + r, color); drawPixel(x0, y0 - r, color);
    drawPixel(x0 + r, y0, color); drawPixel(x0 - r, y0, color);
    while (x < y) {
      if (f >= 0) { y--; ddy += 2; f += ddy; }
      x++; ddx += 2; f += ddx;
      drawPixel(x0 + x, y0 + y, color); drawPixel(x0 - x, y0 + y, color);
      drawPixel(x0 + x, y0 - y, color); drawPixel(x0 - x, y0 - y, color);
      drawPixel(x0 + y, y0 + x, color); drawPixel(x0 - y, y0 + x, color);
      drawPixel(x0 + y, y0 - x, color); drawPixel(x0 - y, y0 - x, color);
    }
  }

  void fillCircle(int16_t x0, int16_t y0, int16_t r, uint16_t color) {
    drawFastVLine(x0, y0 - r, 2 * r + 1, color);
    int16_t f = 1 - r, ddx = 1, ddy = -2 * r, x = 0, y = r;
    while (x < y) {
      if (f >= 0) { y--; ddy += 2; f += ddy; }
      x++; ddx += 2; f += ddx;
      drawFastVLine(x0 + x, y0 - y, 2 * y + 1, color);
      drawFastVLine(x0 - x, y0 - y, 2 * y + 1, color);
      drawFastVLine(x0 + y, y0 - x, 2 * x + 1, color);
      drawFastVLine(x0 - y, y0 - x, 2 * x + 1, color);
    }
  }

  void drawChar(int16_t x, int16_t y, unsigned char c, uint16_t color,
                uint16_t bg, uint8_t sx, uint8_t sy) {
    if (c < 0x20 || c > 0x7E) c = '?';
    if (color != bg) fillRect(x, y, (int16_t)(6 * sx), (int16_t)(8 * sy), bg);
    for (int i = 0; i < 5; i++) {
      uint8_t line = FONT5X7[(c - 0x20) * 5 + i];
      for (int j = 0; j < 8; j++, line >>= 1) {
        if (line & 1) fillRect((int16_t)(x + i * sx), (int16_t)(y + j * sy), sx, sy, color);
      }
    }
  }

  size_t write(uint8_t c) {
    if (c == '\n') { cursor_x = 0; cursor_y += (int16_t)textsize_y * 8; }
    else if (c != '\r') {
      if (wrap && ((cursor_x + textsize_x * 6) > _width)) {
        cursor_x = 0; cursor_y += (int16_t)textsize_y * 8;
      }
      drawChar(cursor_x, cursor_y, c, textcolor, textbgcolor, textsize_x, textsize_y);
      cursor_x += (int16_t)textsize_x * 6;
    }
    return 1;
  }
  size_t print(const char* s) { size_t n = 0; while (*s) n += write((uint8_t)*s++); return n; }
  size_t print(int v) { char b[16]; snprintf(b, sizeof(b), "%d", v); return print(b); }
  size_t print(unsigned v) { char b[16]; snprintf(b, sizeof(b), "%u", v); return print(b); }

protected:
  int16_t _width, _height;
  int16_t cursor_x, cursor_y;
  uint16_t textcolor, textbgcolor;
  uint8_t textsize_x, textsize_y;
  bool wrap;
};

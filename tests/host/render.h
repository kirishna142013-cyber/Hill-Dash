/*
  Hill Dash - 128x64 monochrome renderer.
  Only talks to the display through the Adafruit_GFX / Adafruit_SSD1306 API,
  so the same code can be compiled on a PC against a small shim for previews.
*/
#pragma once
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "game.h"

class Renderer {
public:
  explicit Renderer(Adafruit_SSD1306& display) : gfx(display) {}

  // Draw one full frame into the display buffer (does not call display()).
  void draw(const hc::Game& g);

private:
  Adafruit_SSD1306& gfx;
  float camX_ = 0.0f, camY_ = 0.0f;
  int shakeX_ = 0, shakeY_ = 0;

  // World -> screen pixel helpers.
  int px(float worldX) const;
  int py(float worldY) const;
  void worldPoint(const hc::Game& g, float lx, float ly, float& wx, float& wy) const;

  // Scene layers.
  void beginCamera(const hc::Game& g);
  void drawSky(const hc::Game& g);
  void drawTerrain(const hc::Game& g);
  void drawPickups(const hc::Game& g);
  void drawParticles(const hc::Game& g);
  void drawCar(const hc::Game& g);
  void drawHud(const hc::Game& g);
  void drawBanner(const hc::Game& g);

  // Screens / overlays.
  void drawTitle(const hc::Game& g);
  void drawWrecked(const hc::Game& g);
  void drawGameOver(const hc::Game& g);

  // Drawing helpers.
  void textFg(const char* s, int x, int y, uint8_t size, uint16_t color);
  void text(const char* s, int x, int y, uint8_t size = 1);
  void textCentered(const char* s, int y, uint8_t size = 1);
  void textRight(const char* s, int xRight, int y, uint8_t size = 1, uint16_t color = WHITE);
  void fillPolyScreen(const int16_t* xs, const int16_t* ys, int n, uint16_t color);
  void fillPolyLocal(const hc::Game& g, const float* pts, int n, uint16_t color);
  void lineLocal(const hc::Game& g, float x0, float y0, float x1, float y1, uint16_t color);
  void fillCircleLocal(const hc::Game& g, float lx, float ly, float r, uint16_t color);
  void drawCircleLocal(const hc::Game& g, float lx, float ly, float r, uint16_t color);

  // Small world-space item painters (drawn on the world camera).
  void drawCoinAt(float wx, float wy, const hc::Game& g);
  void drawFuelAt(float wx, float wy, const hc::Game& g);
  void drawWheel(float wx, float wy, float spin, uint8_t radius, bool chunky);
  void drawMiniCan(int x, int y);
};

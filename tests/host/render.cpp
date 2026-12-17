#include "render.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

using namespace hc;

namespace {
constexpr float PI_F = 3.14159265358979f;

inline int iround(float v) { return (int)floorf(v + 0.5f); }
inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// ---- car artwork (local coordinates: +x forward, +y up, pixels) ----------
// Open-top off-roader body. The driver's helmet sits at (HEAD_LX, HEAD_LY)
// so the visual head matches the crash hitbox.
const float BODY[] = {
  -13.0f,  2.4f,   // bed rear top
  -13.0f, -2.2f,   // rear bottom
   11.5f, -2.2f,   // front bottom
   14.3f,  0.2f,   // bumper
   13.6f,  2.5f,   // nose
    6.5f,  3.2f,   // cowl
   -6.0f,  3.2f,   // cab rear floor
   -7.2f,  2.4f    // bed step
};
const int BODY_N = (int)(sizeof(BODY) / sizeof(BODY[0]) / 2);

const float TORSO[] = {
  -1.7f, 3.3f,  2.0f, 3.3f,  1.5f, 6.6f,  -0.9f, 6.6f
};
const int TORSO_N = 4;

// Helmet visor (black cut-out on the front of the helmet).
const float VISOR[] = {
  0.9f, 11.8f,  3.3f, 11.5f,  3.1f, 10.1f,  0.9f, 10.3f
};
const int VISOR_N = 4;

// Roll bar hoop behind the driver (drawn as lines).
const float ROLLBAR[][4] = {
  { -4.6f, 3.0f, -4.2f, 9.4f },
  { -4.2f, 9.4f, -2.6f, 9.8f }
};

// ---- MONSTER: tall pickup body with a load bed (chunky tyres drawn later) --
const float MONSTER_BODY[] = {
  -14.5f,  4.6f,   // bed rear top
  -14.5f, -0.6f,   // rear bottom
   13.2f, -0.6f,   // front bottom
   15.6f,  1.0f,   // bumper
   15.0f,  4.0f,   // nose
   11.5f,  4.9f,   // hood front
    7.4f,  5.0f,   // cowl
   -3.6f,  5.0f,   // cab rear wall
   -3.6f,  3.3f,   // bed floor front
   -8.4f,  3.3f,   // bed floor rear
   -9.2f,  4.8f    // bed side top
};
const int MONSTER_BODY_N = (int)(sizeof(MONSTER_BODY) / sizeof(MONSTER_BODY[0]) / 2);

// ---- RALLY: low wedge coupe with a rear wing ------------------------------
const float RALLY_BODY[] = {
  -14.6f,  1.8f,   // tail top
  -14.6f, -2.0f,   // rear bottom
   12.6f, -2.0f,   // front bottom
   15.8f, -0.6f,   // splitter
   15.2f,  1.2f,   // nose
   10.0f,  2.2f,   // hood
    5.0f,  2.6f,   // cowl
   -5.4f,  2.6f,   // cockpit rear
   -9.6f,  3.4f    // rear deck hump
};
const int RALLY_BODY_N = (int)(sizeof(RALLY_BODY) / sizeof(RALLY_BODY[0]) / 2);

const float RALLY_WING[] = {
  -11.0f, 4.6f,  -15.8f, 5.2f,  -15.8f, 6.0f,  -11.2f, 5.3f
};
const int RALLY_WING_N = 4;

const float RALLY_ROLL[][4] = {
  { -4.4f, 2.7f, -4.3f, 8.4f },
  { -4.3f, 8.4f, -2.7f, 8.7f }
};

} // namespace

// ---------------------------------------------------------------------------
// Camera + coordinate helpers
// ---------------------------------------------------------------------------
void Renderer::beginCamera(const Game& g) {
  if (g.state == TITLE) {
    camX_ = g.carX - 92.0f;
    camY_ = g.camY;
    shakeX_ = shakeY_ = 0;
    return;
  }
  camX_ = g.camX;
  camY_ = g.camY;
  shakeX_ = shakeY_ = 0;
  if (g.state == WRECKED) {
    float k = 1.0f - clampf(g.overTimer / WRECK_HOLD, 0.0f, 1.0f);
    int amp = 1 + (int)(2.5f * k);
    int ph = (int)(g.time * 95.0f);
    shakeX_ = (ph & 1) ? amp : -amp;
    shakeY_ = (ph & 2) ? amp : -amp;
  }
}

int Renderer::px(float worldX) const {
  return iround(worldX - camX_) + shakeX_;
}

int Renderer::py(float worldY) const {
  return iround((float)CAM_BASE_Y - (worldY - camY_)) + shakeY_;
}

void Renderer::worldPoint(const Game& g, float lx, float ly, float& wx, float& wy) const {
  const float c = cosf(g.carAngle), s = sinf(g.carAngle);
  wx = g.carX + lx * c - ly * s;
  wy = g.carY + lx * s + ly * c;
}

// ---------------------------------------------------------------------------
// Text helpers (classic 5x7 font, 6 px advance at size 1)
// ---------------------------------------------------------------------------
void Renderer::textFg(const char* s, int x, int y, uint8_t size, uint16_t color) {
  gfx.setTextSize(size);
  gfx.setTextColor(color);
  gfx.setCursor(x, y);
  gfx.print(s);
}

void Renderer::text(const char* s, int x, int y, uint8_t size) {
  textFg(s, x, y, size, WHITE);
}

void Renderer::textCentered(const char* s, int y, uint8_t size) {
  int w = (int)strlen(s) * 6 * size;
  textFg(s, (SCREEN_W - w) / 2, y, size, WHITE);
}

void Renderer::textRight(const char* s, int xRight, int y, uint8_t size, uint16_t color) {
  int w = (int)strlen(s) * 6 * size;
  textFg(s, xRight - w, y, size, color);
}

// ---------------------------------------------------------------------------
// Polygon helpers
// ---------------------------------------------------------------------------
void Renderer::fillPolyScreen(const int16_t* xs, const int16_t* ys, int n, uint16_t color) {
  if (n < 3) return;
  int yMin = ys[0], yMax = ys[0];
  for (int i = 1; i < n; i++) {
    if (ys[i] < yMin) yMin = ys[i];
    if (ys[i] > yMax) yMax = ys[i];
  }
  if (yMax < 0 || yMin >= SCREEN_H) return;
  if (yMin < 0) yMin = 0;
  if (yMax > SCREEN_H - 1) yMax = SCREEN_H - 1;

  float xi[20];
  for (int y = yMin; y <= yMax; y++) {
    const float yc = (float)y + 0.5f;
    int m = 0;
    for (int i = 0; i < n; i++) {
      const int j = (i + 1 == n) ? 0 : i + 1;
      const float ya = (float)ys[i], yb = (float)ys[j];
      if ((ya <= yc && yb > yc) || (yb <= yc && ya > yc)) {
        const float xa = (float)xs[i], xb = (float)xs[j];
        xi[m++] = xa + (yc - ya) * (xb - xa) / (yb - ya);
        if (m >= 20) break;
      }
    }
    // insertion sort (m is tiny)
    for (int a = 1; a < m; a++) {
      float v = xi[a];
      int b = a - 1;
      while (b >= 0 && xi[b] > v) { xi[b + 1] = xi[b]; b--; }
      xi[b + 1] = v;
    }
    for (int a = 0; a + 1 < m; a += 2) {
      int x0 = (int)ceilf(xi[a] - 0.5f);
      int x1 = (int)floorf(xi[a + 1] - 0.5f);
      if (x1 < x0) continue;
      if (x0 < 0) x0 = 0;
      if (x1 > SCREEN_W - 1) x1 = SCREEN_W - 1;
      if (x1 >= x0) gfx.drawFastHLine(x0, y, x1 - x0 + 1, color);
    }
  }
}

void Renderer::fillPolyLocal(const Game& g, const float* pts, int n, uint16_t color) {
  int16_t xs[20], ys[20];
  if (n > 20) n = 20;
  for (int i = 0; i < n; i++) {
    float wx, wy;
    worldPoint(g, pts[i * 2], pts[i * 2 + 1], wx, wy);
    xs[i] = (int16_t)px(wx);
    ys[i] = (int16_t)py(wy);
  }
  fillPolyScreen(xs, ys, n, color);
}

void Renderer::lineLocal(const Game& g, float x0, float y0, float x1, float y1, uint16_t color) {
  float ax, ay, bx, by;
  worldPoint(g, x0, y0, ax, ay);
  worldPoint(g, x1, y1, bx, by);
  gfx.drawLine(px(ax), py(ay), px(bx), py(by), color);
}

void Renderer::fillCircleLocal(const Game& g, float lx, float ly, float r, uint16_t color) {
  float wx, wy;
  worldPoint(g, lx, ly, wx, wy);
  gfx.fillCircle(px(wx), py(wy), iround(r), color);
}

void Renderer::drawCircleLocal(const Game& g, float lx, float ly, float r, uint16_t color) {
  float wx, wy;
  worldPoint(g, lx, ly, wx, wy);
  gfx.drawCircle(px(wx), py(wy), iround(r), color);
}

// ---------------------------------------------------------------------------
// Sky: sun, drifting clouds, two parallax hill layers
// ---------------------------------------------------------------------------
void Renderer::drawSky(const Game& g) {
  // Sun with slowly turning rays.
  const int sunX = 110, sunY = 12, sunR = 4;
  gfx.fillCircle(sunX, sunY, sunR, WHITE);
  for (int i = 0; i < 8; i++) {
    float a = (float)i * (PI_F / 4.0f) + g.time * 0.25f;
    int x0 = sunX + (int)(cosf(a) * (sunR + 2.0f));
    int y0 = sunY + (int)(sinf(a) * (sunR + 2.0f));
    int x1 = sunX + (int)(cosf(a) * (sunR + 4.0f));
    int y1 = sunY + (int)(sinf(a) * (sunR + 4.0f));
    gfx.drawLine(x0, y0, x1, y1, WHITE);
  }

  // Two clouds (filled puffs) drifting slowly with parallax.
  for (int k = 0; k < 2; k++) {
    float period = 190.0f;
    float cx = period - fmodf(camX_ * 0.12f + (float)k * 83.0f + g.time * 2.2f, period) - 20.0f;
    int x = (int)cx;
    int y = 16 + k * 8;
    gfx.fillCircle(x, y, 3, WHITE);
    gfx.fillCircle(x + 5, y - 2, 4, WHITE);
    gfx.fillCircle(x + 11, y, 3, WHITE);
    gfx.fillRect(x - 3, y, 17, 3, WHITE);
  }

  // Far hills: world-anchored dotted ridge. Near hills: screen-dashed ridge.
  for (int x = 0; x < SCREEN_W; x++) {
    float wxFar = camX_ * 0.18f + (float)x;
    float hFar = 42.0f + 5.0f * sinf(wxFar * 0.085f) + 2.5f * sinf(wxFar * 0.031f + 1.7f);
    int yFar = iround(hFar);
    if (((int)floorf(wxFar / 3.0f) & 1) == 0) gfx.drawPixel(x, yFar, WHITE);

    float wxNear = camX_ * 0.38f + (float)x;
    float hNear = 48.0f + 6.0f * sinf(wxNear * 0.115f + 0.6f) + 2.0f * sinf(wxNear * 0.050f);
    int yNear = iround(hNear);
    if ((x & 1) == 0) gfx.drawPixel(x, yNear, WHITE);
  }
}

// ---------------------------------------------------------------------------
// Terrain: solid crust + dotted soil, closed across cliffs
// ---------------------------------------------------------------------------
void Renderer::drawTerrain(const Game& g) {
  int prevR = 0;
  for (int x = 0; x < SCREEN_W; x++) {
    const float wx = camX_ + (float)(x - shakeX_);
    float r = (float)CAM_BASE_Y - (g.heightAt(wx) - camY_) + (float)shakeY_;
    int row = iround(r);
    if (row < -24) row = -24;
    if (row > 80) row = 80;

    int top = (x == 0) ? row : ((row < prevR) ? row : prevR);
    int bot = (x == 0) ? row + 1 : ((row > prevR) ? row : prevR) + 1;
    // Close steep sections so cliffs have no gaps.
    if (bot >= top) gfx.drawFastVLine(x, top, bot - top + 1, WHITE);

    // Dotted soil texture below the crust.
    for (int y = row + 3; y < SCREEN_H; y++) {
      if (((y + (x << 1)) & 3) == 0) gfx.drawPixel(x, y, WHITE);
    }
    // A speckled second row just under the surface.
    if (((x + row) & 1) == 0 && row + 2 < SCREEN_H) gfx.drawPixel(x, row + 2, WHITE);
    prevR = row;
  }
}

// ---------------------------------------------------------------------------
// Pickups
// ---------------------------------------------------------------------------
void Renderer::drawCoinAt(float wx, float wy, const Game& g) {
  float bob = sinf(g.time * 4.0f + wx * 0.045f) * 1.4f;
  if (wx < camX_ - 8.0f || wx > camX_ + (float)SCREEN_W + 8.0f) return;
  const int cx = px(wx);
  const int cy = py(wy + bob);
  gfx.fillCircle(cx, cy, 3, WHITE);
  gfx.drawFastVLine(cx, cy - 1, 3, BLACK);
  gfx.drawPixel(cx - 1, cy, BLACK);
  gfx.drawPixel(cx + 1, cy, BLACK);
}

void Renderer::drawFuelAt(float wx, float wy, const Game& g) {
  float bob = sinf(g.time * 3.0f + wx * 0.02f) * 1.2f;
  if (wx < camX_ - 10.0f || wx > camX_ + (float)SCREEN_W + 10.0f) return;
  const int cx = px(wx);
  const int cy = py(wy + bob);
  // black halo, white can, cap, handle and an "F" cut-out
  gfx.fillRect(cx - 4, cy - 5, 9, 11, BLACK);
  gfx.fillRect(cx - 3, cy - 3, 7, 7, WHITE);
  gfx.fillRect(cx - 1, cy - 5, 3, 2, WHITE);      // spout / cap
  gfx.fillRect(cx + 2, cy - 5, 2, 3, WHITE);      // handle
  gfx.drawFastVLine(cx - 1, cy - 1, 4, BLACK);    // letter F
  gfx.drawFastHLine(cx - 1, cy - 1, 3, BLACK);
  gfx.drawFastHLine(cx - 1, cy + 1, 2, BLACK);
}

void Renderer::drawPickups(const Game& g) {
  for (int i = 0; i < MAX_PICKUPS; i++) {
    const Pickup& p = g.pickups[i];
    if (!p.active) continue;
    if (p.type == PICKUP_COIN) drawCoinAt(p.x, p.y, g);
    else if (p.type == PICKUP_FUEL) drawFuelAt(p.x, p.y, g);
  }
}

void Renderer::drawParticles(const Game& g) {
  for (int i = 0; i < MAX_PARTICLES; i++) {
    const Particle& p = g.particles[i];
    if (!p.active) continue;
    const int x = px(p.x), y = py(p.y);
    if (x < -2 || x > SCREEN_W + 1 || y < -2 || y > SCREEN_H + 1) continue;
    if (p.kind == PART_DEBRIS) {
      gfx.fillRect(x - 1, y - 1, 2, 2, WHITE);
    } else if (p.kind == PART_SPARK) {
      float a = p.life * 40.0f;
      gfx.drawPixel(x, y, WHITE);
      gfx.drawPixel(x + ((int)a & 1 ? 1 : -1), y, WHITE);
      gfx.drawPixel(x, y + ((int)a & 2 ? 1 : -1), WHITE);
    } else {
      // dust: small speck, thinner as it fades
      if (p.life > p.maxLife * 0.4f || (((int)(p.life * 60.0f)) & 1)) gfx.drawPixel(x, y, WHITE);
    }
  }
}

// ---------------------------------------------------------------------------
// Car
// ---------------------------------------------------------------------------
void Renderer::drawWheel(float wx, float wy, float spin, uint8_t radius, bool chunky) {
  const int cx = px(wx), cy = py(wy);
  const int r = (int)radius;
  if (cx < -16 || cx > SCREEN_W + 16 || cy < -16 || cy > SCREEN_H + 16) return;
  gfx.fillCircle(cx, cy, r, BLACK);
  gfx.drawCircle(cx, cy, r, WHITE);

  if (chunky) {
    // Knobbly off-road tread blocks around the outside of the tyre.
    for (int k = 0; k < 8; k++) {
      float a = spin + (float)k * (PI_F * 0.25f);
      float c = cosf(a), s = sinf(a);
      int x0 = cx + iround(c * (float)(r - 1));
      int y0 = cy + iround(s * (float)(r - 1));
      int x1 = cx + iround(c * (float)(r + 1));
      int y1 = cy + iround(s * (float)(r + 1));
      gfx.drawLine(x0, y0, x1, y1, WHITE);
    }
  }

  // Spokes rotate with the wheel.
  const float rIn = chunky ? 1.8f : (r <= 4 ? 1.0f : 1.6f);
  const float rOut = (float)r - (chunky ? 2.0f : 1.0f);
  for (int k = 0; k < 4; k++) {
    float a = spin + (float)k * (PI_F * 0.5f);
    int x0 = cx + iround(cosf(a) * rIn);
    int y0 = cy + iround(sinf(a) * rIn);
    int x1 = cx + iround(cosf(a) * rOut);
    int y1 = cy + iround(sinf(a) * rOut);
    gfx.drawLine(x0, y0, x1, y1, WHITE);
  }
  gfx.fillCircle(cx, cy, chunky ? 2 : 1, WHITE);
}

void Renderer::drawCar(const Game& g) {
  const CarSpec& cs = g.spec();
  const uint8_t car = (g.carIndex < CAR_COUNT) ? g.carIndex : 0;

  // Suspension arms (mount -> wheel centre).
  for (int i = 0; i < 2; i++) {
    gfx.drawLine(px(g.wheels[i].mountX), py(g.wheels[i].mountY),
                 px(g.wheels[i].x), py(g.wheels[i].y), WHITE);
  }

  if (car == CAR_MONSTER) {
    // Tall roll bar and twin exhaust stacks behind the cab.
    lineLocal(g, -4.6f, 5.0f, -4.6f, 10.2f, WHITE);
    lineLocal(g, -4.4f, 5.0f, -4.4f, 10.2f, WHITE);
    lineLocal(g, -4.7f, 10.2f, -2.8f, 10.6f, WHITE);
    lineLocal(g, -4.5f, 10.4f, -2.9f, 10.8f, WHITE);
    lineLocal(g, -5.6f, 4.9f, -5.6f, 8.7f, WHITE);
    lineLocal(g, -5.6f, 8.7f, -6.5f, 9.0f, WHITE);
    lineLocal(g, -6.5f, 4.8f, -6.5f, 7.8f, WHITE);
    lineLocal(g, -6.5f, 7.8f, -7.2f, 8.0f, WHITE);

    fillPolyLocal(g, MONSTER_BODY, MONSTER_BODY_N, WHITE);
    lineLocal(g, -13.8f, 0.8f, 14.6f, 0.6f, BLACK);    // belt stripe
    lineLocal(g, -3.4f, 3.2f, -3.4f, 1.2f, BLACK);     // door shut line
    lineLocal(g, 8.6f, 4.2f, 11.4f, 4.05f, BLACK);     // hood vent 1
    lineLocal(g, 8.8f, 3.5f, 11.0f, 3.38f, BLACK);     // hood vent 2
    fillCircleLocal(g, 13.9f, 2.9f, 0.9f, BLACK);      // headlight
    lineLocal(g, -14.5f, 3.0f, -13.4f, 3.0f, BLACK);   // tail light
    // Bull bar on the nose.
    lineLocal(g, 15.3f, 0.9f, 16.1f, 3.2f, WHITE);
    lineLocal(g, 15.9f, 0.4f, 16.6f, 2.4f, WHITE);

    // Plain windscreen frame.
    lineLocal(g, 7.2f, 5.1f, 5.9f, 7.4f, WHITE);
    lineLocal(g, 5.9f, 7.4f, 6.4f, 7.5f, WHITE);
  } else if (car == CAR_RALLY) {
    // Rear wing on two stalks and a low roll hoop.
    lineLocal(g, -12.6f, 3.0f, -12.7f, 4.8f, WHITE);
    lineLocal(g, -14.2f, 1.8f, -14.4f, 5.2f, WHITE);
    fillPolyLocal(g, RALLY_WING, RALLY_WING_N, WHITE);
    for (unsigned i = 0; i < sizeof(RALLY_ROLL) / sizeof(RALLY_ROLL[0]); i++) {
      lineLocal(g, RALLY_ROLL[i][0], RALLY_ROLL[i][1], RALLY_ROLL[i][2], RALLY_ROLL[i][3], WHITE);
    }

    fillPolyLocal(g, RALLY_BODY, RALLY_BODY_N, WHITE);
    lineLocal(g, -14.0f, -0.9f, 14.8f, -0.8f, BLACK);   // side stripe
    // Racing roundel on the door.
    fillCircleLocal(g, 6.2f, 0.7f, 1.8f, BLACK);
    fillCircleLocal(g, 6.2f, 0.7f, 1.0f, WHITE);
    fillCircleLocal(g, 13.8f, 0.5f, 0.9f, BLACK);        // headlight
    lineLocal(g, -14.5f, 1.1f, -13.5f, 1.1f, BLACK);     // tail light

    // Low raked windscreen.
    lineLocal(g, 5.2f, 2.7f, 3.6f, 5.4f, WHITE);
    lineLocal(g, 3.6f, 5.4f, 4.1f, 5.5f, WHITE);
  } else {
    // BUGGY: roll bar, open-top off-roader body.
    for (unsigned i = 0; i < sizeof(ROLLBAR) / sizeof(ROLLBAR[0]); i++) {
      lineLocal(g, ROLLBAR[i][0], ROLLBAR[i][1], ROLLBAR[i][2], ROLLBAR[i][3], WHITE);
    }

    fillPolyLocal(g, BODY, BODY_N, WHITE);
    // Lower belt-line stripe (cut out in black).
    lineLocal(g, -11.5f, 0.3f, 12.5f, 0.1f, BLACK);
    // Headlight and tail light.
    fillCircleLocal(g, 12.2f, 1.6f, 0.9f, BLACK);
    lineLocal(g, -13.0f, 1.3f, -12.0f, 1.3f, BLACK);

    // Windscreen frame.
    lineLocal(g, 5.6f, 3.3f, 4.4f, 6.1f, WHITE);
    lineLocal(g, 4.4f, 6.1f, 4.9f, 6.2f, WHITE);
  }

  // Driver: torso, arm to the steering wheel, then helmet + visor.
  fillPolyLocal(g, TORSO, TORSO_N, WHITE);
  // torso outline
  for (int i = 0; i < TORSO_N; i++) {
    int j = (i + 1) % TORSO_N;
    lineLocal(g, TORSO[i * 2], TORSO[i * 2 + 1], TORSO[j * 2], TORSO[j * 2 + 1], BLACK);
  }
  lineLocal(g, 1.3f, 6.0f, 4.2f, 5.0f, WHITE);   // arm
  lineLocal(g, 4.2f, 5.0f, 4.6f, 4.6f, WHITE);   // hand / wheel rim
  lineLocal(g, 4.0f, 4.2f, 4.9f, 5.4f, WHITE);   // steering wheel

  fillCircleLocal(g, HEAD_LX, HEAD_LY, 3.2f, WHITE);
  fillPolyLocal(g, VISOR, VISOR_N, BLACK);
  // Helmet highlight stripe (different accent per car).
  if (car == CAR_RALLY) {
    lineLocal(g, -2.2f, 12.2f, -0.2f, 12.5f, BLACK);
    lineLocal(g, -2.0f, 10.6f, -0.8f, 10.6f, BLACK);
  } else if (car == CAR_MONSTER) {
    lineLocal(g, -2.3f, 11.8f, -2.0f, 12.8f, BLACK);
    lineLocal(g, -1.4f, 11.9f, -1.1f, 12.7f, BLACK);
  } else {
    lineLocal(g, -1.9f, 11.9f, -1.2f, 12.6f, BLACK);
    lineLocal(g, -2.2f, 11.0f, -2.0f, 12.0f, BLACK);
  }

  // Wheels in front of the chassis.
  drawWheel(g.wheels[0].x, g.wheels[0].y, g.wheels[0].spin, cs.wheelR, cs.chunky);
  drawWheel(g.wheels[1].x, g.wheels[1].y, g.wheels[1].spin, cs.wheelR, cs.chunky);
}

// ---------------------------------------------------------------------------
// HUD
// ---------------------------------------------------------------------------
void Renderer::drawMiniCan(int x, int y) {
  // 7x9 jerry can icon with its top-left at (x, y).
  gfx.fillRect(x + 1, y, 3, 2, WHITE);       // cap
  gfx.fillRect(x + 5, y, 2, 2, WHITE);       // handle top
  gfx.fillRect(x, y + 2, 7, 7, WHITE);       // body
  gfx.drawFastVLine(x + 1, y + 3, 5, BLACK); // letter F
  gfx.drawFastHLine(x + 1, y + 3, 3, BLACK);
  gfx.drawFastHLine(x + 1, y + 5, 2, BLACK);
}

void Renderer::drawHud(const Game& g) {
  // --- fuel gauge (left) ---
  const bool low = g.fuel < FUEL_LOW_LEVEL;
  const bool lowBlink = low && (((int)(g.time * 5.0f) & 1) != 0);
  drawMiniCan(2, 1);
  gfx.drawRect(11, 2, 39, 7, WHITE);
  int fillW = iround(clampf(g.fuel, 0.0f, 100.0f) * 0.37f);
  if (fillW > 0) {
    gfx.fillRect(12, 4, fillW, 3, WHITE);
    if (lowBlink) gfx.fillRect(12, 4, fillW, 3, BLACK);
  }
  // Fuel pump nozzle tip on the bar
  gfx.drawFastHLine(50, 5, 2, WHITE);

  // --- distance (centre) ---
  char buf[16];
  snprintf(buf, sizeof(buf), "%uM", (unsigned)g.distanceM);
  textRight(buf, 84, 2, 1, WHITE);

  // --- coins (right) ---
  const int coinX = 94, coinY = 6;
  gfx.fillCircle(coinX, coinY, 3, WHITE);
  gfx.drawFastVLine(coinX, coinY - 1, 3, BLACK);
  snprintf(buf, sizeof(buf), "%u", (unsigned)g.coins);
  textRight(buf, 125, 2, 1, WHITE);
}

void Renderer::drawBanner(const Game& g) {
  if (g.bannerTime <= 0.0f || g.banner[0] == '\0') return;
  if (g.bannerTime < 0.28f && (((int)(g.bannerTime * 30.0f)) & 1)) return; // quick flicker out
  const int len = (int)strlen(g.banner);
  const int w = len * 6 + 10;
  const int x = (SCREEN_W - w) / 2;
  const int y = 26;
  gfx.fillRect(x, y, w, 13, BLACK);
  gfx.drawRect(x, y, w, 13, WHITE);
  text(g.banner, x + 5, y + 3, 1);
}

// ---------------------------------------------------------------------------
// Title screen
// ---------------------------------------------------------------------------
void Renderer::drawTitle(const Game& g) {
  // Title bar.
  gfx.fillRect(0, 0, SCREEN_W, 20, WHITE);
  textFg("HILL DASH", 10, 3, 2, BLACK);

  // Left text block.
  text("ESP8266", 6, 23, 1);
  text("BRAKE:CAR", 6, 32, 1);

  // Blinking start prompt.
  if (((int)(g.time * 2.0f) & 1) == 0) {
    gfx.fillRect(4, 42, 62, 11, WHITE);
    textFg("PRESS GAS", 8, 44, 1, BLACK);
  } else {
    gfx.drawRect(4, 42, 62, 11, WHITE);
    text("PRESS GAS", 8, 44, 1);
  }

  // Best distance (bottom left).
  char buf[24];
  snprintf(buf, sizeof(buf), "BEST %uM", (unsigned)g.bestM);
  gfx.fillRect(2, 54, 66, 9, BLACK);
  text(buf, 5, 55, 1);

  // Selected car badge (bottom right); flashes inverted right after a change.
  snprintf(buf, sizeof(buf), "<%s>", g.spec().name);
  const int bw = (int)strlen(buf) * 6 + 4;
  const int bx = SCREEN_W - bw - 1;
  const bool flash = g.carHintTime > 0.0f && (((int)(g.carHintTime * 12.0f) & 1) == 0);
  if (flash) {
    gfx.fillRect(bx, 54, bw, 9, WHITE);
    textFg(buf, bx + 2, 55, 1, BLACK);
  } else {
    gfx.fillRect(bx, 54, bw, 9, BLACK);
    gfx.drawRect(bx, 54, bw, 9, WHITE);
    text(buf, bx + 2, 55, 1);
  }
}

// ---------------------------------------------------------------------------
// Wrecked splash and game-over panel
// ---------------------------------------------------------------------------
void Renderer::drawWrecked(const Game& g) {
  const char* msg = (g.endReason == END_FUEL) ? "NO FUEL!" : "CRASH!";
  const int len = (int)strlen(msg);
  const int w = len * 12 + 16;
  const int x = (SCREEN_W - w) / 2;
  const int y = 21;
  gfx.fillRect(x, y, w, 21, BLACK);
  gfx.drawRect(x, y, w, 21, WHITE);
  textFg(msg, x + 8, y + 3, 2, WHITE);
}

void Renderer::drawGameOver(const Game& g) {
  char buf[24];
  // Full-screen panel with a 1 px frame.
  gfx.fillRect(0, 0, SCREEN_W, SCREEN_H, BLACK);
  gfx.drawRect(0, 0, SCREEN_W, SCREEN_H, WHITE);

  // Header bar: "NO FUEL!" / "WRECKED!" (both 8 characters at size 2).
  const char* header = (g.endReason == END_FUEL) ? "NO FUEL!" : "WRECKED!";
  gfx.fillRect(7, 2, 114, 16, WHITE);
  textFg(header, 16, 3, 2, BLACK);

  // Stats rows (8 px pitch, 7 px glyphs).
  const int labelX = 8, valueX = 118;
  text("DIST", labelX, 20, 1);
  snprintf(buf, sizeof(buf), "%u M", (unsigned)g.distanceM);
  textRight(buf, valueX, 20, 1);

  text("COINS", labelX, 28, 1);
  snprintf(buf, sizeof(buf), "%u (+%u)", (unsigned)g.coins, (unsigned)g.coins * 10u);
  textRight(buf, valueX, 28, 1);

  text("FLIPS", labelX, 36, 1);
  snprintf(buf, sizeof(buf), "+%u", (unsigned)g.flipBonus);
  textRight(buf, valueX, 36, 1);

  // Score bar (inverted).
  gfx.fillRect(7, 44, 114, 11, WHITE);
  textFg("SCORE", 11, 46, 1, BLACK);
  snprintf(buf, sizeof(buf), "%u", (unsigned)g.score());
  textRight(buf, 117, 46, 1, BLACK);

  // Footer: show the car picker briefly after BRAKE cycles the car, then the
  // blinking retry prompt.
  if (g.carHintTime > 0.0f) {
    snprintf(buf, sizeof(buf), "<%s> BRK:CAR", g.spec().name);
    gfx.fillRect(7, 55, 114, 9, WHITE);
    textFg(buf, (SCREEN_W - (int)strlen(buf) * 6) / 2, 56, 1, BLACK);
  } else if (((int)(g.time * 2.2f) & 1) == 0) {
    if (g.newBest) {
      textCentered("NEW BEST!  PRESS GAS", 56, 1);
    } else {
      textCentered("PRESS GAS TO RETRY", 56, 1);
    }
  }
}

// ---------------------------------------------------------------------------
// Frame
// ---------------------------------------------------------------------------
void Renderer::draw(const Game& g) {
  beginCamera(g);
  gfx.fillScreen(BLACK);
  gfx.startWrite();

  drawSky(g);
  drawTerrain(g);

  if (g.state == TITLE) {
    drawCar(g);
    drawTitle(g);
  } else {
    drawPickups(g);
    drawCar(g);
    drawParticles(g);
    if (g.state == PLAYING || g.state == WRECKED) drawHud(g);
    if (g.state == WRECKED) drawWrecked(g);
    else if (g.state == GAME_OVER) drawGameOver(g);
    else drawBanner(g);
  }

  gfx.endWrite();
}

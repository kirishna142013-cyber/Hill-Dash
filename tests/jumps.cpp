#include <cstdio>
#include <cstdlib>
#include <cmath>
#include "game.h"
using namespace hc;
static float wrapPi(float a) { while (a > 3.14159265f) a -= 6.2831853f; while (a < -3.14159265f) a += 6.2831853f; return a; }
static Input smartInput(const Game& g) {
  if (!g.grounded()) {
    const float t = 0.18f;
    const float pg = wrapPi(g.carAngle + g.carOmega * t + 0.5f * AIR_TORQUE_GAS * t * t);
    const float pb = wrapPi(g.carAngle + g.carOmega * t - 0.5f * AIR_TORQUE_BRAKE * t * t);
    return (fabsf(pg) < fabsf(pb)) ? Input{true, false} : Input{false, true};
  }
  if (g.carAngle > 0.50f && g.carOmega > 0.2f) return {false, false};
  if (g.carAngle > 0.75f) return {false, true};
  return {true, false};
}
int main(int argc, char** argv) {
  uint32_t seed = (argc > 1) ? (uint32_t)strtoul(argv[1], nullptr, 0) : 1u;
  float maxT = (argc > 2) ? (float)atof(argv[2]) : 60.0f;
  float minAir = (argc > 3) ? (float)atof(argv[3]) : 0.20f;
  Game g; g.begin(seed, 0); g.startRun(seed);
  bool air = false; float tAir = 0, t = 0, y0 = 0, x0 = 0; float peak = 0; float rot = 0, lastAng = 0;
  while (g.state == PLAYING && t < maxT) {
    g.update(1.0f / 60.0f, smartInput(g));
    g.takeEvents();
    t += 1.0f / 60.0f;
    bool now = !g.grounded();
    if (now && !air) { air = true; tAir = 0; y0 = g.carY; x0 = g.carX; peak = -1000; rot = 0; lastAng = g.carAngle; }
    if (now) {
      tAir += 1.0f / 60.0f;
      float dy = g.carY - g.heightAt(g.carX);
      if (dy > peak) peak = dy;
      float da = g.carAngle - lastAng; if (da > 3.14159f) da -= 6.2831853f; if (da < -3.14159f) da += 6.2831853f; rot += da; lastAng = g.carAngle;
    }
    if (!now && air) {
      air = false;
      if (tAir >= minAir) printf("t=%5.2f x=%6.1f air=%.2fs dx=%5.1f dy=%5.1f peakH=%4.1f rot=%5.1fdeg landAng=%5.1fdeg vx=%5.1f\n",
          t, g.carX, tAir, g.carX - x0, g.carY - y0, peak, rot*57.3f, g.carAngle*57.3f, g.carVX);
    }
  }
  printf("END %s t=%.2f dist=%u reason=%d\n", g.state == PLAYING ? "timeout" : "stopped", t, g.distanceM, g.endReason);
}

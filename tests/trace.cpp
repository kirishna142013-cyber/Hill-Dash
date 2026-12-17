#include <cstdio>
#include <cstdlib>
#include <cmath>
#include "game.h"
using namespace hc;
int main(int argc, char** argv) {
  uint32_t seed = (argc > 1) ? (uint32_t)strtoul(argv[1], nullptr, 0) : 1u;
  Game g; g.begin(seed, 0); g.startRun(seed);
  float t = 0; float nextPrint = 0;
  while (g.state == PLAYING && t < 30) {
    g.update(1.0f / 60.0f, {true, false});
    g.takeEvents();
    t += 1.0f / 60.0f;
    if (t >= nextPrint || g.state != PLAYING) {
      nextPrint += 0.1f;
      float co = cosf(g.carAngle), si = sinf(g.carAngle);
      float hx = g.carX + HEAD_LX * co - HEAD_LY * si;
      float hy = g.carY + HEAD_LX * si + HEAD_LY * co;
      printf("t=%5.2f x=%6.1f gh=%5.1f relY=%5.1f ang=%6.1f om=%5.2f vx=%6.1f vy=%6.1f c=%d%d headClr=%5.1f air=%.2f\n",
             t, g.carX, g.heightAt(g.carX), g.carY - g.heightAt(g.carX), g.carAngle * 180 / 3.14159265f,
             g.carOmega, g.carVX, g.carVY, g.wheels[0].contact, g.wheels[1].contact,
             hy - g.heightAt(hx) - HEAD_R, g.airTime);
    }
  }
  printf("END state=%d reason=%d t=%.2f x=%.1f dist=%u\n", g.state, g.endReason, t, g.carX, g.distanceM);
}

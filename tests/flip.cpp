#include <cstdio>
#include <cstdlib>
#include <cmath>
#include "game.h"
using namespace hc;
int main(int argc, char** argv) {
  uint32_t seed = (argc > 3) ? (uint32_t)strtoul(argv[3], nullptr, 0) : 1u;
  float threshold = (argc > 1) ? (float)atof(argv[1]) : 0.0f; // brake in air if airTime > threshold
  float maxT = (argc > 2) ? (float)atof(argv[2]) : 120.0f;
  Game g; g.begin(seed, 0); g.startRun(seed);
  float t = 0; int flips = 0; float maxAir = 0;
  uint16_t ev = 0;
  while (g.state == PLAYING && t < maxT) {
    Input in = {true, false};
    if (!g.grounded()) {
      in = (g.airTime > threshold) ? Input{false, true} : Input{false, false};
    } else if (g.carAngle > 0.5f && g.carOmega > 0.2f) {
      in = {false, false};
    }
    g.update(1.0f / 60.0f, in); t += 1.0f / 60.0f;
    if (g.airTime > maxAir) maxAir = g.airTime;
    uint16_t e = g.takeEvents();
    if (e & EV_FLIP) { flips++; printf("FLIP at t=%.2f x=%.0f dist=%u bonus=%u banner=%s\n", t, g.carX, g.distanceM, g.flipBonus, g.banner); }
  }
  printf("END state=%d reason=%d t=%.1f dist=%u flips=%d bonus=%u maxAir=%.2f coins=%u\n", g.state, g.endReason, t, g.distanceM, flips, g.flipBonus, maxAir, g.coins);
}

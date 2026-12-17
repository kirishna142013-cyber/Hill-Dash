// Terrain probe for tuning: prints height and local slope in a world-x range.
// Build: g++ -O2 -std=c++11 -I.. probe.cpp ../game.cpp -o probe
#define private public
#include "game.h"
#undef private
#include <cstdio>
#include <cstdlib>
#include <cmath>
using namespace hc;
int main(int argc, char** argv) {
  uint32_t seed = (argc > 1) ? (uint32_t)strtoul(argv[1], nullptr, 0) : 1u;
  int x0 = (argc > 2) ? atoi(argv[2]) : 0;
  int x1 = (argc > 3) ? atoi(argv[3]) : 2000;
  Game g; g.begin(seed, 0);
  if (argc > 4) {
    // Dump the raw terrain control segments instead of sampled heights.
    g.rngState = seed ? seed : 0x9E3779B9u;
    for (int i = 0; i < 4; i++) g.rng();
    g.resetTerrain();
    g.terrainGen = 0;
    g.startSegment();
    for (int i = 0; i < 400; i++) {
      if (i > 0) { g.terrainGen = g.segEnd; g.startSegment(); }
      const float a = (float)g.segStart * TERRAIN_STEP, b = (float)g.segEnd * TERRAIN_STEP;
      if (b >= (float)x0) {
        printf("seg x=%6.1f..%6.1f h=%6.1f -> %6.1f  m=%5.2f -> %5.2f  nextMode=%d jumps=%d\n",
               a, b, g.segH0, g.segH1, g.segM0, g.segM1, g.featureMode, g.jumpsDone);
      }
      if (a > (float)x1) break;
    }
    return 0;
  }
  g.ensureTerrain((float)x1 + 64.0f);
  for (int x = x0; x <= x1; x += 8) {
    float h = g.heightAt((float)x);
    float s = (g.heightAt((float)x + 2) - g.heightAt((float)x - 2)) * 0.25f;
    printf("x=%5d h=%6.1f slope=%5.2f (%5.1fdeg)\n", x, h, s, atanf(s) * 57.3f);
  }
  return 0;
}

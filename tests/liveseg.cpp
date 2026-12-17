// Temporary terrain inspector: runs the smart bot and prints each terrain
// segment as it is generated during actual gameplay.
#define private public
#include "game.h"
#undef private
#include <cstdio>
#include <cstdlib>
#include <cmath>
using namespace hc;

static float wrapPi(float a) {
  while (a > 3.14159265f) a -= 6.2831853f;
  while (a < -3.14159265f) a += 6.2831853f;
  return a;
}
static Input smartInput(const Game& g) {
  if (g.state != PLAYING) return {false, false};
  if (!g.grounded()) {
    const float t = 0.18f;
    const float k = g.spec().airTorque;
    const float tg = AIR_TORQUE_GAS * k, tb = AIR_TORQUE_BRAKE * k;
    const float pg = wrapPi(g.carAngle + g.carOmega * t + 0.5f * tg * t * t);
    const float pb = wrapPi(g.carAngle + g.carOmega * t - 0.5f * tb * t * t);
    return (fabsf(pg) < fabsf(pb)) ? Input{true, false} : Input{false, true};
  }
  const float gs = atan2f(g.heightAt(g.carX + 5.0f) - g.heightAt(g.carX - 5.0f), 10.0f);
  const float pitchErr = g.carAngle - gs;
  if (pitchErr > 0.40f && g.carOmega > 0.15f) return {false, false};
  if (pitchErr > 0.55f) return {false, true};
  return {true, false};
}
int main(int argc, char** argv) {
  uint32_t seed = (argc > 1) ? (uint32_t)strtoul(argv[1], nullptr, 0) : 1u;
  int car = (argc > 2) ? atoi(argv[2]) : 0;
  float maxT = (argc > 3) ? (float)atof(argv[3]) : 240.0f;
  int maxSegs = (argc > 4) ? atoi(argv[4]) : 200;
  bool stats = (argc > 5) && argv[5][0] == 's';
  Game g; g.begin(seed, 0); g.selectCar((uint8_t)car); g.carHintTime = 0; g.startRun(seed);
  uint32_t lastStart = 0xFFFFFFFFu;
  uint32_t lastGen = g.terrainGen;
  int segs = 0;
  double sumAbsSlope = 0, maxAbsSlope = 0; int nSlope = 0;
  double hist[6] = {0,0,0,0,0,0}; // |slope| buckets: <0.2, <0.35, <0.5, <0.7, <0.9, >=0.9
  double maxStep = 0; // largest single-sample height change (cliff detector)
  double sumH = 0, minH = 1e9, maxH = -1e9; int nH = 0;
  float t = 0;
  while (g.state == PLAYING && t < maxT) {
    g.update(1.0f / 60.0f, smartInput(g)); g.takeEvents(); t += 1.0f / 60.0f;
    if (!stats) {
      if (g.segStart != lastStart) {
        lastStart = g.segStart;
        segs++;
        if (segs <= maxSegs) {
          printf("%3d x=%7.1f..%7.1f (%5.1fm) h=%6.1f->%6.1f m=%5.2f->%5.2f mode=%d jumps=%d cd=%d zone=%d car=%6.1f\n",
                 segs, g.segStart * TERRAIN_STEP, g.segEnd * TERRAIN_STEP,
                 (g.segEnd - g.segStart) * TERRAIN_STEP / PX_PER_M,
                 g.segH0, g.segH1, g.segM0, g.segM1, (int)g.featureMode, g.jumpsDone, g.jumpCountdown,
                 (int)g.terrainZone, g.carX);
        }
      }
    }
    // Sample every newly generated terrain step exactly once.
    for (uint32_t i = (lastGen > 0 ? lastGen - 1u : 0u); i + 1u < g.terrainGen; i++) {
      const float hA = g.terrain[i & (TERRAIN_N - 1)];
      const float hB = g.terrain[(i + 1u) & (TERRAIN_N - 1)];
      const float diff = fabsf(hB - hA);
      if (diff > maxStep) maxStep = diff;
      sumH += hA; nH++;
      if (hA < minH) minH = hA;
      if (hA > maxH) maxH = hA;
      const double a = diff / TERRAIN_STEP;
      sumAbsSlope += a; nSlope++;
      if (a > maxAbsSlope) maxAbsSlope = a;
      if (a < 0.2) hist[0]++; else if (a < 0.35) hist[1]++; else if (a < 0.5) hist[2]++;
      else if (a < 0.7) hist[3]++; else if (a < 0.9) hist[4]++; else hist[5]++;
    }
    lastGen = g.terrainGen;
  }
  if (stats) {
    printf("seed=%u car=%d dist=%u time=%.1f meanH=%.1f [%.0f..%.0f] mean|slope|=%.3f max|slope|=%.3f maxStep=%.1fpx hist(<.2,<.35,<.5,<.7,<.9,>=.9)=",
           seed, car, g.distanceM, t, nH ? sumH / nH : 0.0, minH, maxH, nSlope ? sumAbsSlope / nSlope : 0.0, maxAbsSlope, maxStep);
    for (int i = 0; i < 6; i++) printf("%s%.2f", i ? "," : "", nSlope ? hist[i] / nSlope : 0.0);
    printf("\n");
  }
  return 0;
}

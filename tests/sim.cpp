// Quick headless simulation runner used while tuning.
// Build: g++ -O2 -std=c++11 -I.. sim.cpp ../game.cpp -o sim
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include "game.h"

using namespace hc;

static float wrapPi(float a) {
  while (a > 3.14159265f) a -= 6.2831853f;
  while (a < -3.14159265f) a += 6.2831853f;
  return a;
}

static Input smartInput(const Game& g) {
  if (g.state != PLAYING) return {false, false};
  const bool air = !g.grounded();
  if (air) {
    // Try to arrive upright: predict the angle a moment ahead under each input.
    const float t = 0.18f;
    const float k = g.spec().airTorque;
    const float tg = AIR_TORQUE_GAS * k;
    const float tb = AIR_TORQUE_BRAKE * k;
    const float pg = wrapPi(g.carAngle + g.carOmega * t + 0.5f * tg * t * t);
    const float pb = wrapPi(g.carAngle + g.carOmega * t - 0.5f * tb * t * t);
    return (fabsf(pg) < fabsf(pb)) ? Input{true, false} : Input{false, true};
  }
  // On the ground: mostly gas; back off if the chassis is pitched well above
  // the local terrain slope (wheelie control).
  const float gs = atan2f(g.heightAt(g.carX + 5.0f) - g.heightAt(g.carX - 5.0f), 10.0f);
  const float pitchErr = g.carAngle - gs;
  if (pitchErr > 0.40f && g.carOmega > 0.15f) return {false, false};
  if (pitchErr > 0.55f) return {false, true};
  return {true, false};
}

int main(int argc, char** argv) {
  uint32_t seed0 = (argc > 4) ? (uint32_t)strtoul(argv[4], nullptr, 0) : 1u;
  int runs = (argc > 2) ? atoi(argv[2]) : 10;
  float maxTime = (argc > 3) ? (float)atof(argv[3]) : 240.0f;
  bool smart = (argc > 1 && argv[1][0] == 's');
  int car = (argc > 5) ? atoi(argv[5]) : 0;
  if (car < 0 || car >= CAR_COUNT) car = 0;
  double sumDist = 0, sumCoins = 0, sumFuelEnds = 0, sumCrashes = 0;
  int wall = 0;
  for (int r = 0; r < runs; r++) {
    uint32_t seed = seed0 + (uint32_t)r * 7919u;
    Game g;
    g.begin(seed, 0);
    g.selectCar((uint8_t)car);
    g.carHintTime = 0.0f;
    g.startRun(seed);
    float t = 0;
    float maxAir = 0;
    int flipsEvents = 0;
    uint16_t ev = 0;
    bool done = false;
    while (!done && t < maxTime) {
      Input in = smart ? smartInput(g) : Input{true, false};
      g.update(1.0f / 60.0f, in);
      ev |= g.takeEvents();
      t += 1.0f / 60.0f;
      if (g.airTime > maxAir) maxAir = g.airTime;
      if (!std::isfinite(g.carX) || !std::isfinite(g.carY) || !std::isfinite(g.carAngle)) {
        printf("seed %u: NaN at t=%.2f\n", seed, t);
        wall++;
        done = true;
      }
      if (g.state == GAME_OVER) done = true;
    }
    flipsEvents = __builtin_popcount(ev & EV_FLIP);
    printf("seed %6u: %s %-8s t=%5.1fs dist=%4um coins=%3u flips=%2u bonus=%4u score=%5u fuel=%5.1f maxAir=%.2f\n",
           seed, done ? "END" : "TIMEOUT", g.endReason == END_CRASH ? "CRASH" : (g.endReason == END_FUEL ? "NOFUEL" : "-"),
           t, g.distanceM, g.coins, flipsEvents, g.flipBonus, g.score(), g.fuel, maxAir);
    sumDist += g.distanceM;
    sumCoins += g.coins;
    if (g.endReason == END_FUEL) sumFuelEnds++;
    if (g.endReason == END_CRASH) sumCrashes++;
  }
  printf("AVG dist=%.1fm coins=%.1f crashes=%.0f fuelEnds=%.0f nan=%d (car=%s)\n",
         sumDist / runs, sumCoins / runs, sumCrashes, sumFuelEnds, wall, carSpec((uint8_t)car).name);
  return 0;
}

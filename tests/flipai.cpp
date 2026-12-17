// Predictive "stunt bot": estimates airtime by cloning the simulation with
// neutral input (air rotation does not change the centre-of-mass path), then
// plans gas -> brake timing to try a flip and still land upright.
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include "game.h"
using namespace hc;

static float wrap(float a) {
  while (a > 3.14159265f) a -= 6.2831853f;
  while (a < -3.14159265f) a += 6.2831853f;
  return a;
}

// Time until a wheel touches the ground (neutral air inputs).
static float airTimeLeft(const Game& g) {
  Game c = g;
  c.takeEvents();
  for (int i = 0; i < 240; i++) {
    c.update(1.0f / 120.0f, Input{false, false});
    if (c.grounded() || c.state != PLAYING) return (float)(i + 1) / 120.0f;
  }
  return 2.0f;
}

struct Plan { float gasTime; float landErr; float landOmega; };

// Simulate the actual policy: hold gas for tGas, then (for a flip) brake
// until the last 0.22 s, then level with a short look-ahead controller.
static float simPlan(float T, float a0, float w0, float tGas, int flipsWanted, float* omegaOut,
                     float tg, float tb) {
  float a = a0, w = w0, t = 0.0f;
  const float dt = 1.0f / 200.0f;
  while (t < T - 1e-5f) {
    float step = (T - t < dt) ? (T - t) : dt;
    float tr;
    if (t < tGas) tr = tg;
    else if (flipsWanted > 0 && t < T - 0.22f) tr = -tb;
    else {
      const float la = 0.16f;
      float pg = wrap(a + w * la + 0.5f * tg * la * la);
      float pb = wrap(a + w * la - 0.5f * tb * la * la);
      tr = (fabsf(pg) < fabsf(pb)) ? tg : -tb;
    }
    w += (tr - ANG_DAMP_AIR * w) * step;
    if (w > MAX_OMEGA) w = MAX_OMEGA;
    if (w < -MAX_OMEGA) w = -MAX_OMEGA;
    a += w * step;
    t += step;
  }
  if (omegaOut) *omegaOut = w;
  return fabsf(wrap(a));
}

static Plan bestPlan(float T, float a0, float w0, int flipsWanted, float tg, float tb) {
  Plan best = { 0.0f, 1e9f, 0.0f };
  if (flipsWanted == 0) {
    best.landErr = simPlan(T, a0, w0, 0.0f, 0, &best.landOmega, tg, tb);
    return best;
  }
  for (int k = 0; k <= (int)(T * 100.0f); k++) {
    float tGas = (float)k / 100.0f;
    float om = 0.0f;
    // Only backflips (gas -> nose up) are attempted here.
    float err = simPlan(T, a0, w0, tGas, flipsWanted, &om, tg, tb);
    if (err < best.landErr) { best.gasTime = tGas; best.landErr = err; best.landOmega = om; }
  }
  return best;
}

int main(int argc, char** argv) {
  int runs = (argc > 1) ? atoi(argv[1]) : 6;
  float maxT = (argc > 2) ? (float)atof(argv[2]) : 180.0f;
  uint32_t seed0 = (argc > 3) ? (uint32_t)strtoul(argv[3], nullptr, 0) : 1u;
  int wantFlips = (argc > 4) ? atoi(argv[4]) : 1; // flips to attempt when airtime allows
  float minFlipAir = (argc > 5) ? (float)atof(argv[5]) : 0.80f;
  float traceFrom = (argc > 6) ? (float)atof(argv[6]) : -1.0f;
  float traceTo = traceFrom + 1.2f;
  int car = (argc > 7) ? atoi(argv[7]) : 0;
  if (car < 0 || car >= CAR_COUNT) car = 0;
  int totalFlips = 0, totalRuns = 0, crashRuns = 0; double sumDist = 0;

  for (int r = 0; r < runs; r++) {
    uint32_t seed = seed0 + (uint32_t)r * 7919u;
    Game g; g.begin(seed, 0); g.selectCar((uint8_t)car); g.carHintTime = 0.0f; g.startRun(seed);
    float t = 0; int flips = 0; float maxAir = 0;
    bool inAir = false, planValid = false;
    float planGas = 0.0f, airT = 0.0f, airRot = 0.0f, lastAng = 0.0f, T = 0.0f;
    int planFlips = 0;
    while (g.state == PLAYING && t < maxT) {
      Input in = {false, false};
      if (g.grounded()) {
        // Ground policy: full gas, but ease off / brake if the chassis is
        // pitched well above the local terrain slope (wheelie control).
        const float gs = atan2f(g.heightAt(g.carX + 5.0f) - g.heightAt(g.carX - 5.0f), 10.0f);
        const float pitchErr = g.carAngle - gs;
        if (pitchErr > 0.40f && g.carOmega > 0.15f) in = {false, false};
        else if (pitchErr > 0.55f) in = {false, true};
        else in = {true, false};
        inAir = false; planValid = false;
      } else {
        if (!inAir) { inAir = true; planValid = false; airT = 0.0f; airRot = 0.0f; lastAng = g.carAngle; }
        if (!planValid) {
          T = airTimeLeft(g);
          int wf = 0;
          if (T >= minFlipAir) {
            wf = wantFlips;
            // A single flip needs roughly this much airtime; multi-flip scales up.
            while (wf > 1 && T < 0.42f * (float)wf + 0.45f) wf--;
          }
          const float kAir = g.spec().airTorque;
          Plan p = bestPlan(T, g.carAngle, g.carOmega, wf, AIR_TORQUE_GAS * kAir, AIR_TORQUE_BRAKE * kAir);
          planGas = p.gasTime; planFlips = wf; planValid = true;
          if (T > 0.55f)
            printf("  [seed %u] takeoff t=%.1f x=%.0f T=%.2f ang=%.0f flips=%d plan(gas %.2fs, err %.0fdeg)\n",
                   seed, t, g.carX, T, g.carAngle * 57.3f, wf, planGas, p.landErr * 57.3f);
        }
        // Follow plan: gas for planGas seconds, then brake (or smart-level).
        if (airT < planGas) in = {true, false};
        else if (planFlips > 0 && airT < T - 0.22f) in = {false, true};
        else {
          float dt = 0.16f;
          const float kAir = g.spec().airTorque;
          float pg = wrap(g.carAngle + g.carOmega * dt + 0.5f * AIR_TORQUE_GAS * kAir * dt * dt);
          float pb = wrap(g.carAngle + g.carOmega * dt - 0.5f * AIR_TORQUE_BRAKE * kAir * dt * dt);
          in = (fabsf(pg) < fabsf(pb)) ? Input{true, false} : Input{false, true};
        }
      }
      bool wasAir = inAir;
      float beforeAng = g.carAngle;
      g.update(1.0f / 60.0f, in); t += 1.0f / 60.0f;
      if (r == 0 && t >= traceFrom && t <= traceTo) {
        float co = cosf(g.carAngle), si = sinf(g.carAngle);
        float hx = g.carX + HEAD_LX * co - HEAD_LY * si;
        float hy = g.carY + HEAD_LX * si + HEAD_LY * co;
        printf("    t=%5.2f x=%6.1f relY=%5.1f ang=%6.1f om=%5.2f vx=%6.1f vy=%6.1f c=%d%d in=%d%d headClr=%5.1f state=%d\n",
               t, g.carX, g.carY - g.heightAt(g.carX), g.carAngle * 57.3f, g.carOmega, g.carVX, g.carVY,
               g.wheels[0].contact, g.wheels[1].contact, in.gas, in.brake,
               hy - g.heightAt(hx) - HEAD_R, (int)g.state);
      }
      if (!g.grounded()) {
        airT += 1.0f / 60.0f;
        float da = g.carAngle - beforeAng;
        if (da > 3.14159f) da -= 6.2831853f; if (da < -3.14159f) da += 6.2831853f;
        airRot += da;
      } else if (wasAir) {
        if (airT > 0.35f) printf("  [seed %u] landed t=%.1f x=%.0f air=%.2f rot=%.0fdeg endAng=%.0fdeg\n",
                                 seed, t, g.carX, airT, airRot * 57.3f, g.carAngle * 57.3f);
      }
      if (g.airTime > maxAir) maxAir = g.airTime;
      uint16_t e = g.takeEvents();
      if (e & EV_FLIP) flips++;
    }
    printf("seed %u: %s reason=%d t=%.1f dist=%u flips=%d bonus=%u coins=%u maxAir=%.2f fuel=%.0f banner='%s'\n",
           seed, g.state == PLAYING ? "RUNNING" : "END", (int)g.endReason, t, g.distanceM, flips, g.flipBonus, g.coins, maxAir, g.fuel, g.banner);
    totalFlips += flips; sumDist += g.distanceM; if (g.endReason == END_CRASH) crashRuns++; totalRuns++;
  }
  printf("AVG dist=%.0f flips/run=%.2f crashes=%d/%d (car=%s)\n", sumDist / totalRuns, (double)totalFlips / totalRuns, crashRuns, totalRuns, carSpec((uint8_t)car).name);
  return 0;
}

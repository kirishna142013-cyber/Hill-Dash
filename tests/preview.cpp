// Desktop preview harness: drives the real game + renderer with a shim
// SSD1306 and saves scaled 24-bit BMP screenshots for visual inspection.
// Build: g++ -O2 -std=c++11 -Ihost -Ishim preview.cpp host/game.cpp host/render.cpp -o preview
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <string>
#include "game.h"
#include "render.h"
#include "shim/Adafruit_SSD1306.h"

using namespace hc;

static float wrapPi(float a) {
  while (a > 3.14159265f) a -= 6.2831853f;
  while (a < -3.14159265f) a += 6.2831853f;
  return a;
}

// Ground policy shared with the test bots: gas, with wheelie control.
static Input groundInput(const Game& g) {
  const float gs = atan2f(g.heightAt(g.carX + 5.0f) - g.heightAt(g.carX - 5.0f), 10.0f);
  const float pitchErr = g.carAngle - gs;
  if (pitchErr > 0.40f && g.carOmega > 0.15f) return {false, false};
  if (pitchErr > 0.55f) return {false, true};
  return {true, false};
}

static float airTimeLeft(const Game& g) {
  Game c = g;
  c.takeEvents();
  for (int i = 0; i < 240; i++) {
    c.update(1.0f / 120.0f, Input{false, false});
    if (c.grounded() || c.state != PLAYING) return (float)(i + 1) / 120.0f;
  }
  return 2.0f;
}

struct Plan { float gasTime; float err; };

static float simPlan(float T, float a0, float w0, float tGas, int flipsWanted, float* om,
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
      float pg = wrapPi(a + w * la + 0.5f * tg * la * la);
      float pb = wrapPi(a + w * la - 0.5f * tb * la * la);
      tr = (fabsf(pg) < fabsf(pb)) ? tg : -tb;
    }
    w += (tr - ANG_DAMP_AIR * w) * step;
    if (w > MAX_OMEGA) w = MAX_OMEGA;
    if (w < -MAX_OMEGA) w = -MAX_OMEGA;
    a += w * step;
    t += step;
  }
  if (om) *om = w;
  return fabsf(wrapPi(a));
}

static Plan bestPlan(float T, float a0, float w0, int flipsWanted, float tg, float tb) {
  Plan best = {0.0f, 1e9f};
  if (flipsWanted == 0) {
    best.err = simPlan(T, a0, w0, 0.0f, 0, nullptr, tg, tb);
    return best;
  }
  for (int k = 0; k <= (int)(T * 100.0f); k++) {
    float err = simPlan(T, a0, w0, (float)k / 100.0f, flipsWanted, nullptr, tg, tb);
    if (err < best.err) { best.gasTime = (float)k / 100.0f; best.err = err; }
  }
  return best;
}

// Stunt bot state.
struct Bot {
  bool inAir = false, planValid = false;
  float planGas = 0.0f, airT = 0.0f, T = 0.0f;
  int planFlips = 0;

  Input decide(const Game& g) {
    if (g.grounded()) { inAir = false; planValid = false; return groundInput(g); }
    if (!inAir) { inAir = true; planValid = false; airT = 0.0f; }
    const float kAir = g.spec().airTorque;
    const float tg = AIR_TORQUE_GAS * kAir;
    const float tb = AIR_TORQUE_BRAKE * kAir;
    if (!planValid) {
      T = airTimeLeft(g);
      int wf = 0;
      if (T >= 0.80f) { wf = 1; }
      Plan p = bestPlan(T, g.carAngle, g.carOmega, wf, tg, tb);
      planGas = p.gasTime; planFlips = wf; planValid = true;
    }
    if (airT < planGas) return {true, false};
    if (planFlips > 0 && airT < T - 0.22f) return {false, true};
    const float dt = 0.16f;
    float pg = wrapPi(g.carAngle + g.carOmega * dt + 0.5f * tg * dt * dt);
    float pb = wrapPi(g.carAngle + g.carOmega * dt - 0.5f * tb * dt * dt);
    return (fabsf(pg) < fabsf(pb)) ? Input{true, false} : Input{false, true};
  }
  void advance(float dt, bool nowAir) { if (nowAir) airT += dt; }
};

static Adafruit_SSD1306 display(SCREEN_W, SCREEN_H);
static Renderer renderer(display);
static int shotCount = 0;
static std::string outDir = ".";

static void shot(const Game& g, const char* name) {
  renderer.draw(g);
  char path[512];
  snprintf(path, sizeof(path), "%s/%02d_%s.bmp", outDir.c_str(), ++shotCount, name);
  display.saveBmp(path, 4);
  printf("wrote %s\n", path);
}

int main(int argc, char** argv) {
  if (argc > 1) outDir = argv[1];

  // ---- 1-3. Title screen with each selectable car ----------------------
  {
    Game g; g.begin(424242u, 1234u);
    for (int i = 0; i < 8; i++) g.update(1.0f / 60.0f, {false, false});
    shot(g, "title_buggy");
    g.selectCar(CAR_MONSTER);
    for (int i = 0; i < 8; i++) g.update(1.0f / 60.0f, {false, false});
    shot(g, "title_monster");
    g.selectCar(CAR_RALLY);
    for (int i = 0; i < 2; i++) g.update(1.0f / 60.0f, {false, false});  // badge flash state
    shot(g, "title_rally");
  }

  // ---- 2. Early gameplay (grounded, coins + fuel can in view) ----------
  {
    uint32_t seed = 7920u;
    Game g; g.begin(seed, 1234u); g.startRun(seed);
    Bot bot;
    float t = 0.0f;
    bool saved = false;
    while (g.state == PLAYING && t < 6.0f && !saved) {
      Input in = bot.decide(g);
      bool wasAir = !g.grounded();
      g.update(1.0f / 60.0f, in); t += 1.0f / 60.0f;
      bot.advance(1.0f / 60.0f, !g.grounded());
      g.takeEvents();
      // Pick a moment on the ground with a fuel can somewhere on screen.
      if (g.grounded() && !wasAir && t > 2.0f && g.carVX > 120.0f) {
        bool can = false;
        for (int i = 0; i < MAX_PICKUPS; i++)
          if (g.pickups[i].active && g.pickups[i].type == PICKUP_FUEL &&
              g.pickups[i].x > g.camX + 20 && g.pickups[i].x < g.camX + 120) can = true;
        if (can) { shot(g, "ride_coins_fuel"); saved = true; }
      }
    }
    if (!saved) shot(g, "ride_coins_fuel");
  }

  // ---- 3. Airborne over rolling hills (no tutorial popup) ----------------
  {
    uint32_t seed = 7920u;
    Game g; g.begin(seed, 1234u); g.startRun(seed);
    Bot bot;
    float t = 0.0f; bool saved = false;
    while (g.state == PLAYING && t < 30.0f && !saved) {
      Input in = bot.decide(g);
      g.update(1.0f / 60.0f, in); t += 1.0f / 60.0f;
      bot.advance(1.0f / 60.0f, !g.grounded());
      g.takeEvents();
      if (!g.grounded() && g.airTime > 0.30f && g.carY - g.heightAt(g.carX) > 24.0f) {
        shot(g, "airborne_over_hills"); saved = true;
      }
    }
    if (!saved) shot(g, "airborne_over_hills");
  }

  // ---- 4. Mid-flip with flip bonus banner after landing -----------------
  {
    uint32_t seed = 55434u;
    Game g; g.begin(seed, 1234u); g.startRun(seed);
    Bot bot;
    float t = 0.0f, airRot = 0.0f; bool savedAir = false; bool savedBonus = false;
    while (g.state == PLAYING && t < 200.0f && !(savedAir && savedBonus)) {
      bool wasGrounded = g.grounded();
      float prevAng = g.carAngle;
      Input in = bot.decide(g);
      g.update(1.0f / 60.0f, in); t += 1.0f / 60.0f;
      bot.advance(1.0f / 60.0f, !g.grounded());
      uint16_t ev = g.takeEvents();
      if (!g.grounded()) {
        float da = g.carAngle - prevAng;
        if (da > 3.14159f) da -= 6.2831853f;
        if (da < -3.14159f) da += 6.2831853f;
        airRot += da;
        // Capture at roughly 200 degrees of rotation, high in the air.
        if (!savedAir && fabsf(airRot) > 3.5f && g.carY - g.heightAt(g.carX) > 40.0f) {
          shot(g, "mid_flip"); savedAir = true;
        }
      } else if (!wasGrounded) {
        airRot = 0.0f;
      }
      if ((ev & EV_FLIP) && !savedBonus && savedAir) {
        // let the banner settle for a couple of frames
        for (int k = 0; k < 3; k++) {
          Input in2 = bot.decide(g);
          g.update(1.0f / 60.0f, in2); bot.advance(1.0f / 60.0f, !g.grounded()); g.takeEvents();
        }
        shot(g, "flip_bonus_banner"); savedBonus = true;
      }
    }
  }

  // ---- 5. Low fuel warning ---------------------------------------------
  {
    uint32_t seed = 7920u;
    Game g; g.begin(seed, 1234u); g.startRun(seed);
    Bot bot; float t = 0.0f;
    while (g.state == PLAYING && t < 4.5f) {
      Input in = bot.decide(g); g.update(1.0f / 60.0f, in); t += 1.0f / 60.0f;
      bot.advance(1.0f / 60.0f, !g.grounded()); g.takeEvents();
    }
    g.fuel = 15.0f; g.takeEvents();
    for (int k = 0; k < 6; k++) {
      Input in = bot.decide(g); g.update(1.0f / 60.0f, in);
      bot.advance(1.0f / 60.0f, !g.grounded()); g.takeEvents();
    }
    shot(g, "low_fuel");
  }

  // ---- 6. Crash splash + 7. game-over panel ------------------------------
  {
    uint32_t seed = 1u;
    Game g; g.begin(seed, 300u); g.startRun(seed);
    float t = 0.0f; bool savedWreck = false, savedOver = false;
    while (t < 40.0f && !savedOver) {
      g.update(1.0f / 60.0f, {true, false}); t += 1.0f / 60.0f;
      g.takeEvents();
      if (g.state == WRECKED && !savedWreck && g.overTimer > 0.12f) {
        shot(g, "wrecked_splash"); savedWreck = true;
      }
      if (g.state == GAME_OVER && !savedOver) {
        for (int k = 0; k < 20; k++) g.update(1.0f / 60.0f, {false, false});
        shot(g, "game_over"); savedOver = true;
      }
    }
  }

  // ---- 8. Game over with a new best + fuel-out reason -------------------
  {
    uint32_t seed = 7920u;
    Game g; g.begin(seed, 100u); g.startRun(seed);
    Bot bot; float t = 0.0f; bool drained = false;
    while (g.state != GAME_OVER && t < 150.0f) {
      if (!drained && t > 30.0f && g.grounded()) { g.fuel = 0.0f; drained = true; }
      Input in = (g.state == PLAYING) ? bot.decide(g) : Input{false, false};
      g.update(1.0f / 60.0f, in); t += 1.0f / 60.0f;
      bot.advance(1.0f / 60.0f, !g.grounded()); g.takeEvents();
    }
    for (int k = 0; k < 20; k++) g.update(1.0f / 60.0f, {false, false});
    printf("scenario 8: reason=%d dist=%u coins=%u flips=%u newBest=%d\n", (int)g.endReason,
           g.distanceM, g.coins, g.flipBonus, (int)g.newBest);
    shot(g, "game_over_fuel_newbest");
  }

  // ---- 12-13. Monster and Rally cars in action --------------------------
  {
    const uint8_t cars[2] = { CAR_MONSTER, CAR_RALLY };
    const char* names[2] = { "monster_ride", "rally_ride" };
    for (int c = 0; c < 2; c++) {
      uint32_t seed = 7920u;
      Game g; g.begin(seed, 1234u); g.selectCar(cars[c]); g.carHintTime = 0.0f; g.startRun(seed);
      Bot bot; float t = 0.0f;
      while (g.state == PLAYING && t < 12.0f) {
        Input in = bot.decide(g);
        g.update(1.0f / 60.0f, in); t += 1.0f / 60.0f;
        bot.advance(1.0f / 60.0f, !g.grounded()); g.takeEvents();
        if (t > 3.5f && g.grounded() && g.carVX > 110.0f) break;
      }
      printf("scenario %s: t=%.2f dist=%u car=%s\n", names[c], t, g.distanceM, g.spec().name);
      shot(g, names[c]);
    }
  }

  // ---- 14. Car picker on the game-over panel ----------------------------
  {
    uint32_t seed = 1u;
    Game g; g.begin(seed, 300u); g.startRun(seed);
    float t = 0.0f;
    while (g.state != GAME_OVER && t < 40.0f) {
      g.update(1.0f / 60.0f, {true, false}); t += 1.0f / 60.0f; g.takeEvents();
    }
    for (int k = 0; k < 20; k++) g.update(1.0f / 60.0f, {false, false});
    g.cycleCar();
    for (int k = 0; k < 3; k++) g.update(1.0f / 60.0f, {false, false});
    shot(g, "game_over_pick_car");
  }
  return 0;
}

#include "game.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

namespace hc {

namespace {
constexpr float PI_F = 3.14159265358979f;
constexpr float TWO_PI_F = 6.28318530717959f;

inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}
inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }

float hermite(float h0, float m0, float h1, float m1, float dx, float t) {
  float t2 = t * t;
  float t3 = t2 * t;
  return (2.0f * t3 - 3.0f * t2 + 1.0f) * h0 +
         (t3 - 2.0f * t2 + t) * m0 * dx +
         (-2.0f * t3 + 3.0f * t2) * h1 +
         (t3 - t2) * m1 * dx;
}
} // namespace

// ---------------------------------------------------------------------------
// Car table: handling differences and visual style
//   Top speed ~ sqrt(ENGINE_FORCE*engine / (DRAG*drag))
//   BUGGY   balanced all-rounder
//   MONSTER torquey, grippy, slow to turn in the air, lower top speed
//   RALLY   fastest and most agile in the air, but slippery on the hills
// ---------------------------------------------------------------------------
namespace {
const CarSpec CAR_SPECS[CAR_COUNT] = {
  // name       engine  brake  grip   drag   air    tilt   wheelR chunky
  { "BUGGY",     1.00f, 1.00f, 1.00f, 1.00f, 1.00f, 1.00f, 5, false },
  { "MONSTER",   1.16f, 1.05f, 1.12f, 1.22f, 0.85f, 1.10f, 5, true  },
  { "RALLY",     1.16f, 0.95f, 0.95f, 0.98f, 1.18f, 0.95f, 4, false }
};
} // namespace

const CarSpec& carSpec(uint8_t idx) {
  return CAR_SPECS[(idx < CAR_COUNT) ? idx : 0];
}

void Game::selectCar(uint8_t idx) {
  if (idx >= CAR_COUNT) idx = 0;
  if (idx == carIndex && carHintTime > 0.0f) return;
  carIndex = idx;
  carHintTime = 1.1f;
}

void Game::cycleCar() {
  selectCar((uint8_t)((carIndex + 1u) % CAR_COUNT));
}

// ---------------------------------------------------------------------------
// Random numbers (xorshift32)
// ---------------------------------------------------------------------------
uint32_t Game::rng() {
  uint32_t x = rngState;
  x ^= x << 13;
  x ^= x >> 17;
  x ^= x << 5;
  rngState = x;
  return x;
}
float Game::rand01() { return (float)(rng() >> 8) * (1.0f / 16777216.0f); }
float Game::randRange(float a, float b) { return a + (b - a) * rand01(); }
int Game::randInt(int a, int b) {
  if (b <= a) return a;
  return a + (int)(rng() % (uint32_t)(b - a + 1));
}

// ---------------------------------------------------------------------------
// Terrain: sampled every 4 px into a ring buffer. Each segment is a cubic
// Hermite curve between control points, so slopes are smooth and continuous.
// ---------------------------------------------------------------------------
float Game::difficultyAt(float x) const {
  // Quick square-root ramp: the hills turn nasty after only a few hundred
  // metres and reach full difficulty at about 240 m.
  float u = clampf((x - 200.0f) / 2200.0f, 0.0f, 1.0f);
  return sqrtf(u);
}

// ---------------------------------------------------------------------------
// Terrain styles: the road is built in zones that each have their own
// character, and a new style is picked every 56-120 m so the landscape keeps
// changing. Every style is still a random mix of segment lengths, slopes and
// heights, so no two stretches look the same.
// ---------------------------------------------------------------------------
enum TerrainZone : uint8_t {
  ZONE_ROLLING = 0,  // flowing hills, rare jumps
  ZONE_HILLS,        // long climbs / descents and big rolling hills
  ZONE_JUMPS,        // frequent ramps, drop-offs and tabletops
  ZONE_WHOOP,        // bumpy washboard sections
  ZONE_MIXED,        // a bit of everything
  ZONE_COUNT
};

struct ZoneSpec {
  uint8_t gapLo, gapHi;     // rolling features between jumps
  uint8_t whoopChance;      // % chance a free feature starts a whoop chain
  uint8_t climbChance;      // % chance a free feature starts a climb/descent
  uint8_t tabletopChance;   // % of jumps that are tabletops instead of drops
};

const ZoneSpec ZONES[ZONE_COUNT] = {
  { 10, 18,  4, 10, 35 },
  {  7, 13,  3, 34, 15 },
  {  1,  4,  2,  6, 45 },
  {  8, 15, 46,  4, 25 },
  {  4,  9, 14, 15, 30 }
};

// Average slope that keeps a Hermite segment's every slope within [-S, S].
// The derivative of a cubic Hermite is a quadratic Bezier with control
// values m0, P, m1 where P = 3*avg - m0 - m1; keeping m0, P and m1 inside
// [-S, S] guarantees the whole curve does too.
inline float boundAvg(float m0, float m1, float S, float avg) {
  const float lo = (m0 + m1 - S) * (1.0f / 3.0f);
  const float hi = (m0 + m1 + S) * (1.0f / 3.0f);
  return clampf(avg, lo, hi);
}

void Game::resetTerrain() {
  terrainGen = 0;
  segActive = false;
  segStart = segEnd = 0;
  segH0 = segH1 = segM0 = segM1 = 0.0f;
  featureMode = 0;
  jumpKind = 0;
  jumpsDone = 0;
  jumpCountdown = randInt(3, 5);
  terrainZone = (uint8_t)ZONE_COUNT;   // force a fresh zone on the first segment
  zoneEnd = 0;
  chainLeft = 0;
  chainSign = 0;
  terrainBase = 0.0f;
}

void Game::startSegment() {
  const uint32_t n = terrainGen;
  if (n == 0) {
    // Flat starting grid.
    segStart = 0;
    segEnd = (uint32_t)(START_FLAT / TERRAIN_STEP);
    segH0 = segH1 = segM0 = segM1 = 0.0f;
    segActive = true;
    return;
  }

  const float x = (float)n * TERRAIN_STEP;
  const float d = difficultyAt(x);
  const float u = clampf((x - 200.0f) / 2800.0f, 0.0f, 1.0f); // 0 -> 1 jump strength
  const float S = 0.32f + 0.52f * d;         // slope limit: ~18 -> 40 degrees
  const float lmax = 16.0f + 34.0f * d;      // height range grows with difficulty
  const float halfBand = lmax + 20.0f;       // steering scale around the baseline
  // Jump crests and landing slopes may be a bit steeper than normal hills so
  // cars get real hang time, while still being smooth slopes rather than
  // vertical cliffs.
  const float Sdrop = S * 1.18f;
  const float h0 = segH1;
  const float m0 = segM1;
  // The steering baseline slowly follows the terrain instead of being pinned
  // to absolute height 0: there is no floor or ceiling where hills flatten
  // out, and after a big jump drop the following features naturally climb
  // back toward the baseline.
  const float rel = (h0 - terrainBase) / halfBand;
  terrainBase += (h0 - terrainBase) * 0.035f;
  float m1 = 0.0f;
  float Slim = S;                            // slope limit for this segment
  int dxS = 10;
  float a = 0.0f;                            // average slope over the segment

  // A new terrain style is picked between features so jumps are never cut
  // in half. The first jump is always kept early as a warm-up.
  if (featureMode == 0 && n >= zoneEnd) {
    uint8_t z;
    do {
      z = (uint8_t)randInt(0, ZONE_COUNT - 1);
    } while (z == terrainZone);
    terrainZone = z;
    zoneEnd = n + (uint32_t)randInt(140, 300);   // one style lasts 56-120 m
    const ZoneSpec& nz = ZONES[terrainZone];
    if (jumpsDone == 0) {
      jumpCountdown = randInt(3, 5);
    } else {
      int gHi = nz.gapHi - (int)d;
      if (gHi < nz.gapLo + 1) gHi = nz.gapLo + 1;
      jumpCountdown = randInt(nz.gapLo, gHi);
    }
  }
  const ZoneSpec& Z = ZONES[terrainZone];

  if (featureMode == 1) {
    // ---- crest / lip right after a launch ramp ----
    if (jumpsDone <= 1) {
      // tiny warm-up hop
      m1 = clampf(-randRange(0.18f, 0.32f), -S, S);
      dxS = randInt(8, 12);
      a = 0.5f * (m0 + m1) - 0.02f;
    } else if (jumpKind == 1) {
      // tabletop: short rounded top that only falls away gently
      m1 = -S * randRange(0.08f, 0.22f);
      dxS = randInt(7, 11);
      a = boundAvg(m0, m1, S, 0.5f * (m0 + m1) - 0.04f * S);
    } else {
      // Drop-off jump: bend the ground from the ramp's upward lip down to a
      // steep (but legal) downhill slope. Choosing an average slope near the
      // lower bound makes the crest tight without ever exceeding Slim, so the
      // car launches off a lip while the landing side falls away below it.
      Slim = Sdrop;
      m1 = -Sdrop * randRange(0.72f, 1.00f);
      dxS = randInt(7, 12 - (int)(2.0f * d));
      if (dxS < 6) dxS = 6;
      const float aLo = (m0 + m1 - Slim) * (1.0f / 3.0f);
      a = lerpf(0.5f * (m0 + m1), aLo, randRange(0.55f, 1.00f));
    }
    featureMode = 2;
  } else if (featureMode == 2) {
    // ---- landing zone under a jump ----
    if (jumpsDone <= 1 || jumpKind == 1) {
      // tabletop / warm-up: roll out gently, flattening
      m1 = randRange(-0.15f * S, 0.22f * S);
      dxS = randInt(10, 17);
      a = 0.5f * (m0 + m1) - rel * 0.08f * S;
      featureMode = 0;
    } else {
      // Long downhill landing: the ground drops steeply away beneath the
      // flying car (within the jump slope limit), then the valley run-out
      // rounds it out. Length and steepness vary from jump to jump.
      Slim = Sdrop;
      dxS = randInt(18, 28 - (int)(4.0f * d));
      if (dxS < 16) dxS = 16;
      m1 = -Sdrop * randRange(0.55f, 0.95f);
      float target = -Sdrop * randRange(0.60f, 0.86f);
      a = boundAvg(m0, m1, Slim, target);
      featureMode = 5;
    }
  } else if (featureMode == 5) {
    // ---- valley run-out: round the bottom of the landing slope ----
    Slim = Sdrop;
    m1 = randRange(0.10f, 0.55f) * S;
    dxS = randInt(11, 19);
    a = boundAvg(m0, m1, Slim, 0.5f * (m0 + m1) - rel * 0.22f * S);
    featureMode = 0;
  } else if (featureMode == 3) {
    // ---- whoop chain: short alternating bumps around the current height ----
    m1 = chainSign * S * randRange(0.24f, 0.54f);
    dxS = randInt(4, 8);
    a = 0.5f * (m0 + m1) - rel * 0.08f * S;
    chainSign = (int8_t)(-chainSign);
    if (chainLeft > 0) chainLeft--;
    if (chainLeft <= 0) featureMode = 0;
  } else if (featureMode == 4) {
    // ---- sustained climb or descent ----
    m1 = chainSign * S * randRange(0.28f, 0.66f);
    dxS = randInt(10, 18 - (int)(3.0f * d));
    if (dxS < 8) dxS = 8;
    a = 0.5f * (m0 + m1) - rel * 0.20f * S;
    // Stop the chain once it has done its job near the baseline edges.
    if ((chainSign > 0 && rel > 0.55f) ||
        (chainSign < 0 && rel < -0.55f)) {
      chainLeft = 0;
    }
    if (chainLeft > 0) chainLeft--;
    if (chainLeft <= 0) featureMode = 0;
  } else if (jumpCountdown <= 0) {
    // ---- launch ramp: rises monotonically to an upward lip ----
    float rampSlope, rise;
    if (jumpsDone <= 1) {
      rampSlope = 0.26f;
      rise = 1.2f;
    } else {
      rampSlope = clampf(S * randRange(0.88f, 1.03f), 0.24f, 0.86f);
      rise = (2.0f + 14.0f * u) * randRange(0.85f, 1.15f);
    }
    const float baseWanted = clampf(m0, -rampSlope * 0.50f, rampSlope * 0.55f);
    const float aLo = (m0 + rampSlope - S) * (1.0f / 3.0f);
    const float aHi = (m0 + rampSlope + S) * (1.0f / 3.0f);
    a = clampf(0.5f * (baseWanted + rampSlope), aLo, aHi);
    dxS = (a > 0.04f) ? (int)(rise / (a * TERRAIN_STEP) + 0.5f) : 8;
    const int maxDx = (jumpsDone <= 1) ? 10 : 13;
    if (dxS < 6) dxS = 6;
    if (dxS > maxDx) dxS = maxDx;
    m1 = rampSlope;
    jumpKind = (jumpsDone > 2 && randInt(0, 99) < (int)Z.tabletopChance) ? 1 : 0;
    jumpsDone++;
    int gHi = Z.gapHi - (int)d;
    if (gHi < Z.gapLo + 1) gHi = Z.gapLo + 1;
    jumpCountdown = randInt(Z.gapLo, gHi);
    featureMode = 1;
  } else {
    // ---- free feature: whoops, a climb/descent chain, or a rolling hill ----
    jumpCountdown--;
    const int pick = randInt(0, 99);
    if (pick < (int)Z.whoopChance) {
      // start a whoop chain (this segment is the first bump)
      chainLeft = (uint8_t)randInt(2, 4);
      chainSign = (m0 > 0.0f) ? -1 : 1;
      if (rand01() < 0.35f) chainSign = (int8_t)(-chainSign);
      if (rel < -0.50f) chainSign = 1;
      else if (rel > 0.50f) chainSign = -1;
      m1 = chainSign * S * randRange(0.24f, 0.54f);
      dxS = randInt(4, 8);
      a = 0.5f * (m0 + m1) - rel * 0.14f * S;
      chainSign = (int8_t)(-chainSign);
      chainLeft--;
      if (chainLeft > 0) featureMode = 3;
    } else if (pick < (int)Z.whoopChance + (int)Z.climbChance) {
      // start a sustained climb or descent
      if (rel > 0.42f) chainSign = (rand01() < 0.86f) ? -1 : 1;
      else if (rel < -0.42f) chainSign = (rand01() < 0.86f) ? 1 : -1;
      else chainSign = (rand01() < 0.5f) ? -1 : 1;
      chainLeft = (uint8_t)randInt(2, (rel < -0.6f || rel > 0.6f) ? 5 : 4);
      m1 = chainSign * S * randRange(0.28f, 0.66f);
      dxS = randInt(10, 18 - (int)(3.0f * d));
      if (dxS < 8) dxS = 8;
      a = 0.5f * (m0 + m1) - rel * 0.22f * S;
      chainLeft--;
      if (chainLeft > 0) featureMode = 4;
    } else {
      // Rolling hill: random length class and slope. There is no fixed
      // crest/valley alternation and no hard pinning to the band edge.
      const int lenPick = randInt(0, 99);
      if (lenPick < 18) {
        dxS = randInt(5, 8);
      } else if (lenPick < 55) {
        int lo = 9, hi = 15 - (int)(2.0f * d);
        if (hi < lo + 3) hi = lo + 3;
        dxS = randInt(lo, hi);
      } else {
        int lo = 16, hi = 27 - (int)(5.0f * d);
        if (hi < lo + 4) hi = lo + 4;
        dxS = randInt(lo, hi);
      }
      float sign;
      if (rel > 0.50f) {
        sign = (rand01() < 0.80f) ? -1.0f : 1.0f;       // high up: head down
      } else if (rel < -0.50f) {
        sign = (rand01() < 0.80f) ? 1.0f : -1.0f;       // deep valley: climb
      } else if (fabsf(m0) > 0.10f * S) {
        const float r = rand01();
        if (r < 0.40f) sign = (m0 > 0.0f) ? -1.0f : 1.0f;       // reverse
        else if (r < 0.72f) sign = (m0 > 0.0f) ? 1.0f : -1.0f;  // carry on
        else sign = (rand01() < 0.5f) ? -1.0f : 1.0f;
      } else {
        sign = (rand01() < 0.5f) ? -1.0f : 1.0f;
      }
      float mag;
      if (rand01() < 0.14f) mag = S * randRange(0.08f, 0.30f);  // small kick
      else mag = S * randRange(0.38f, 0.98f);
      m1 = sign * mag;
      // Midpoint arc plus a random bulge so hills come out asymmetric and
      // of many different heights. Away from zero the steering gets stronger
      // so climbs back up after jumps are always found.
      const float steer = (fabsf(rel) > 0.50f) ? 0.36f : ((fabsf(rel) > 0.28f) ? 0.24f : 0.16f);
      const float bulge = (fabsf(rel) > 0.65f) ? 0.09f : 0.16f;
      a = 0.5f * (m0 + m1) - rel * steer * S + randRange(-bulge, bulge) * S;
    }
  }

  // ---- finish the segment: keep every slope of the Hermite curve within
  // [-Slim, Slim] (bounds the control point P = 3*a - m0 - m1 as well) ----
  const float dx = (float)dxS * TERRAIN_STEP;
  const float aLo = (m0 + m1 - Slim) * (1.0f / 3.0f);
  const float aHi = (m0 + m1 + Slim) * (1.0f / 3.0f);
  a = clampf(a, aLo, aHi);
  const float h1 = h0 + a * dx;

  segStart = n;
  segEnd = n + (uint32_t)dxS;
  segH0 = h0;
  segH1 = h1;
  segM0 = m0;
  segM1 = m1;
  segActive = true;
}

void Game::ensureTerrain(float x) {
  uint32_t need = (uint32_t)(x / TERRAIN_STEP) + 2u;
  while (terrainGen <= need) {
    if (!segActive || terrainGen >= segEnd) startSegment();
    const float dx = (float)(segEnd - segStart) * TERRAIN_STEP;
    const float t = (float)(terrainGen - segStart) / (float)(segEnd - segStart);
    terrain[terrainGen & (TERRAIN_N - 1)] =
        hermite(segH0, segM0, segH1, segM1, dx, t);
    terrainGen++;
  }
}

float Game::heightAt(float x) const {
  if (x <= 0.0f) return terrain[0];
  const float fx = x * (1.0f / TERRAIN_STEP);
  const uint32_t i = (uint32_t)fx;
  const uint32_t top = (terrainGen > 0) ? terrainGen - 1u : 0u;
  if (i >= top) return terrain[top & (TERRAIN_N - 1)];
  const float f = fx - (float)i;
  const float a = terrain[i & (TERRAIN_N - 1)];
  const float b = terrain[(i + 1u) & (TERRAIN_N - 1)];
  return a + (b - a) * f;
}

// ---------------------------------------------------------------------------
// Pickups
// ---------------------------------------------------------------------------
bool Game::addPickup(float x, float y, uint8_t type) {
  for (int i = 0; i < MAX_PICKUPS; i++) {
    if (!pickups[i].active) {
      pickups[i] = { x, y, type, true };
      return true;
    }
  }
  return false;
}

int Game::activePickupCount() const {
  int n = 0;
  for (int i = 0; i < MAX_PICKUPS; i++) if (pickups[i].active) n++;
  return n;
}

void Game::fillPickups(float ahead) {
  const int limit = MAX_PICKUPS - 6;

  // Fuel cans: sit on the ground, restore a chunk of fuel.
  while (fuelSpawnX < ahead && activePickupCount() < limit) {
    if (addPickup(fuelSpawnX, heightAt(fuelSpawnX) + 6.5f, PICKUP_FUEL)) {
      fuelSpawnX += randRange(1550.0f, 2150.0f);
    } else {
      break;
    }
  }

  // Coins: small groups, some in arcs that ask for a little air.
  while (coinSpawnX < ahead && activePickupCount() < limit - 4) {
    const int count = randInt(2, 4);
    const bool arc = rand01() < 0.42f;
    const float arcH = arc ? randRange(11.0f, 17.0f) : 0.0f;
    const float span = (float)(count - 1) * 12.0f;
    for (int i = 0; i < count; i++) {
      const float t = (count > 1) ? (float)i / (float)(count - 1) : 0.5f;
      const float px = coinSpawnX + (float)i * 12.0f;
      const float py = heightAt(px) + 10.0f + arcH * sinf(t * PI_F);
      addPickup(px, py, PICKUP_COIN);
    }
    coinSpawnX += span + randRange(230.0f, 360.0f);
  }
}

void Game::cleanupPickups() {
  const float behind = carX - 40.0f;
  for (int i = 0; i < MAX_PICKUPS; i++) {
    if (pickups[i].active && pickups[i].x < behind) pickups[i].active = false;
  }
}

void Game::collectPickups() {
  for (int i = 0; i < MAX_PICKUPS; i++) {
    Pickup& p = pickups[i];
    if (!p.active) continue;
    const float dx = p.x - carX;
    const float dy = p.y - carY;
    const float r = (p.type == PICKUP_FUEL) ? 13.5f : 11.0f;
    if (dx * dx + dy * dy > r * r) continue;

    if (p.type == PICKUP_COIN) {
      coins++;
      events |= EV_COIN;
      burst(p.x, p.y, 4, PART_SPARK);
    } else {
      fuel = clampf(fuel + FUEL_CAN_GAIN, 0.0f, 100.0f);
      fuelEmptyAnnounced = false;
      fuelLowAnnounced = false;
      fuelStopTimer = 0.0f;
      events |= EV_FUEL;
      burst(p.x, p.y, 6, PART_SPARK);
    }
    p.active = false;
  }
}

// ---------------------------------------------------------------------------
// Particles
// ---------------------------------------------------------------------------
void Game::spawnParticle(float x, float y, float vx, float vy, float life, uint8_t kind) {
  for (int i = 0; i < MAX_PARTICLES; i++) {
    if (!particles[i].active) {
      particles[i] = { x, y, vx, vy, life, life, kind, true };
      return;
    }
  }
}

void Game::burst(float x, float y, int count, uint8_t kind) {
  for (int i = 0; i < count; i++) {
    const float a = randRange(0.0f, TWO_PI_F);
    const float sp = randRange(25.0f, 70.0f);
    spawnParticle(x, y, cosf(a) * sp, sinf(a) * sp + 25.0f,
                  randRange(0.25f, 0.5f), kind);
  }
}

void Game::updateParticles(float dt) {
  for (int i = 0; i < MAX_PARTICLES; i++) {
    Particle& p = particles[i];
    if (!p.active) continue;
    p.life -= dt;
    if (p.life <= 0.0f) {
      p.active = false;
      continue;
    }
    p.x += p.vx * dt;
    p.y += p.vy * dt;
    if (p.kind == PART_DUST) {
      p.vx *= 0.96f;
      p.vy += 8.0f * dt;
    } else {
      p.vy -= 220.0f * dt;
    }
  }
}

// ---------------------------------------------------------------------------
// Run lifecycle
// ---------------------------------------------------------------------------
void Game::begin(uint32_t seed, uint16_t savedBest) {
  bestM = savedBest;
  resetRun(seed);
  state = TITLE;
  events = 0;
}

void Game::resetRun(uint32_t seed) {
  rngState = seed ? seed : 0x9E3779B9u;
  // Warm up the generator a little so similar seeds diverge quickly.
  for (int i = 0; i < 4; i++) rng();

  for (int i = 0; i < MAX_PICKUPS; i++) pickups[i].active = false;
  for (int i = 0; i < MAX_PARTICLES; i++) particles[i].active = false;
  banner[0] = '\0';
  bannerTime = 0.0f;

  resetTerrain();
  ensureTerrain(START_X + 760.0f);

  carX = START_X;
  carY = heightAt(carX) + WHEEL_R + REST_LEN - WHEEL_MOUNT_Y + 0.05f;
  carVX = carVY = 0.0f;
  carAngle = 0.0f;
  carOmega = 0.0f;

  for (int i = 0; i < 2; i++) {
    wheels[i] = {};
    wheels[i].mountX = carX + WHEEL_MOUNT_X[i];
    wheels[i].mountY = carY + WHEEL_MOUNT_Y;
    wheels[i].x = wheels[i].mountX;
    wheels[i].y = wheels[i].mountY - REST_LEN;
    wheels[i].contact = false;
    wheels[i].spin = 0.0f;
  }

  fuel = 100.0f;
  distanceM = 0;
  coins = 0;
  flipBonus = 0;
  airTime = 0.0f;
  lastAirTime = 0.0f;
  overTimer = 0.0f;
  time = 0.0f;
  endReason = END_NONE;
  newBest = false;
  carHintTime = 0.0f;
  events = 0;
  input = { false, false };

  accumulator = 0.0f;
  wasAirborne = false;
  airRot = 0.0f;
  fuelStopTimer = 0.0f;
  fuelEmptyAnnounced = false;
  fuelLowAnnounced = false;
  dustTimer = 0.0f;
  engineForceNow = 0.0f;

  camX = carX - 44.0f;
  camY = heightAt(carX);

  coinSpawnX = 150.0f;
  fuelSpawnX = START_X + 900.0f;
  ensureTerrain(carX + 480.0f);
  fillPickups(carX + 360.0f);
}

void Game::startRun(uint32_t seed) {
  resetRun(seed);
  state = PLAYING;
}

void Game::endRun(EndReason why) {
  if (state != PLAYING) return;
  state = WRECKED;
  endReason = why;
  overTimer = 0.0f;
  accumulator = 0.0f;
  carVX = 0.0f;
  carVY = 0.0f;
  carOmega = 0.0f;
  bannerTime = 0.0f;

  if (why == END_CRASH) {
    events |= EV_CRASH;
    burst(carX, carY + 4.0f, 14, PART_DEBRIS);
  } else {
    events |= EV_NO_FUEL;
    burst(carX, carY, 6, PART_DUST);
  }

  if (distanceM > bestM) {
    bestM = distanceM;
    newBest = true;
  }
}

void Game::addBanner(const char* text, float seconds) {
  snprintf(banner, sizeof(banner), "%s", text);
  bannerTime = seconds;
}

// ---------------------------------------------------------------------------
// Physics
// ---------------------------------------------------------------------------
float Game::speed() const { return sqrtf(carVX * carVX + carVY * carVY); }

void Game::stepPhysics(float dt, Input in) {
  const bool gas = in.gas && !in.brake;
  const bool brake = in.brake;
  const bool canDrive = fuel > 0.0f;
  const CarSpec& cs = spec();
  const float engineForce = ENGINE_FORCE * cs.engine;
  const float brakeForce = BRAKE_FORCE * cs.brake;
  const float reverseForce = REVERSE_FORCE * cs.brake;
  const float gripMu = MU * cs.grip;

  const float co = cosf(carAngle);
  const float si = sinf(carAngle);

  float fx = 0.0f;
  float fy = 0.0f;
  float torque = 0.0f;
  int contacts = 0;

  for (int i = 0; i < 2; i++) {
    // Mount (suspension top) and wheel hub (rest position) in world space.
    const float mwx = WHEEL_MOUNT_X[i] * co - WHEEL_MOUNT_Y * si;
    const float mwy = WHEEL_MOUNT_X[i] * si + WHEEL_MOUNT_Y * co;
    const float mx = carX + mwx;
    const float my = carY + mwy;
    const float hubLy = WHEEL_MOUNT_Y - REST_LEN;
    const float wx = carX + WHEEL_MOUNT_X[i] * co - hubLy * si;
    const float wy = carY + WHEEL_MOUNT_X[i] * si + hubLy * co;

    wheels[i].mountX = mx;
    wheels[i].mountY = my;

    const float gh = heightAt(wx);
    const float slope = (heightAt(wx + 2.0f) - heightAt(wx - 2.0f)) * 0.25f;
    const float inv = 1.0f / sqrtf(1.0f + slope * slope);
    const float nx = -slope * inv;
    const float ny = inv;
    const float tx = ny;   // forward along terrain (+x)
    const float ty = -nx;

    // Vertical clearance of a wheel of radius R touching a slope of normal ny.
    const float pen = (gh + WHEEL_R / ny) - wy; // >0 when the spring compresses

    if (pen > 0.0f) {
      const float rx = wx - carX;
      const float ry = wy - carY;
      const float vwx = carVX - carOmega * ry;
      const float vwy = carVY + carOmega * rx;
      const float vn = vwx * nx + vwy * ny;

      float N = SPRING_K * pen - SPRING_DAMP * vn;
      if (pen > SUSP_TRAVEL) {
        const float over = pen - SUSP_TRAVEL;
        N += BUMP_K * over - 0.35f * SPRING_DAMP * vn;
      }
      if (N < 0.0f) N = 0.0f;
      if (N > 5200.0f) N = 5200.0f; // numerical safety net for huge landings

      fx += N * nx;
      fy += N * ny;
      torque += rx * (N * ny) - ry * (N * nx);

      // Traction / braking / reverse along the terrain tangent.
      float drive = 0.0f;
      const float vBodyT = carVX * tx + carVY * ty;
      if (gas && canDrive) {
        drive = engineForce * WHEEL_BIAS[i];
      } else if (brake) {
        if (vBodyT > 18.0f) drive = -brakeForce * WHEEL_BIAS[i];
        else if (canDrive) drive = -reverseForce * WHEEL_BIAS[i];
      }
      const float grip = gripMu * N;
      drive = clampf(drive, -grip, grip);

      // Drive/brake forces push the whole chassis (no raw wheelie torque
      // here; a tuned pitch torque is added once after the wheel loop).
      const float qrx = rx - nx * WHEEL_R;
      const float qry = ry - ny * WHEEL_R;
      fx += drive * tx;
      fy += drive * ty;

      contacts++;
      wheels[i].contact = true;
      const float squash = clampf(pen, 0.0f, 7.0f);
      wheels[i].x = wx;
      wheels[i].y = wy + squash; // visual suspension compression

      const float vqx = carVX - carOmega * qry;
      const float vqy = carVY + carOmega * qrx;
      wheels[i].spin += ((vqx * tx + vqy * ty) / WHEEL_R) * dt;
    } else {
      wheels[i].contact = false;
      wheels[i].x = wx;
      wheels[i].y = wy;
      if (gas && canDrive && i == 0) {
        wheels[i].spin += 15.0f * dt; // wheelspin in the air
      } else if (brake) {
        wheels[i].spin *= (1.0f - 5.0f * dt);
      }
    }
  }

  // Pitch control. On the ground the throttle/brake only lean the chassis a
  // little (arcade wheelie / nose dive). In the air both buttons give full
  // rotation control so backflips and frontflips are possible off big jumps.
  if (contacts == 0) {
    const float airT = cs.airTorque;
    if (gas && canDrive) torque += INERTIA * AIR_TORQUE_GAS * airT;
    else if (brake) torque -= INERTIA * AIR_TORQUE_BRAKE * airT;
  } else {
    const float tilt = cs.tilt;
    if (gas && canDrive) torque += ENGINE_TILT_TORQUE * tilt;
    else if (brake) {
      torque -= ((carVX > 18.0f) ? BRAKE_TILT_TORQUE : REVERSE_TILT_TORQUE) * tilt;
    }
  }

  // Gravity (slightly floaty while fully airborne, for bigger jumps).
  fy -= (contacts == 0) ? GRAVITY_AIR : GRAVITY;

  // Aerodynamic drag (quadratic; thinner in the air so jumps keep momentum).
  const float sp = sqrtf(carVX * carVX + carVY * carVY);
  const float carDrag = DRAG * cs.drag;
  const float dragK = (contacts == 0) ? carDrag * 0.35f : carDrag;
  fx -= dragK * carVX * sp;
  fy -= dragK * carVY * sp;

  // Angular damping.
  const float angDamp = (contacts > 0) ? ANG_DAMP_GROUND : ANG_DAMP_AIR;
  torque -= carOmega * angDamp * INERTIA;

  engineForceNow = (gas && canDrive && contacts > 0) ? engineForce : 0.0f;

  // Semi-implicit Euler integration.
  carVX += fx * dt;
  carVY += fy * dt;
  carOmega = clampf(carOmega + (torque / INERTIA) * dt, -MAX_OMEGA, MAX_OMEGA);

  carX += carVX * dt;
  carY += carVY * dt;
  carAngle += carOmega * dt;
  if (carAngle > PI_F) carAngle -= TWO_PI_F;
  else if (carAngle < -PI_F) carAngle += TWO_PI_F;

  // Keep the car from reversing far behind the starting grid.
  if (carX < 6.0f) {
    carX = 6.0f;
    if (carVX < 0.0f) carVX = 0.0f;
  }

  // ---- distance bookkeeping ----
  const float runDist = (carX - START_X) / PX_PER_M;
  if (runDist > 0.0f) {
    const float m = floorf(runDist);
    if (m > (float)distanceM) distanceM = (uint16_t)((m > 9999.0f) ? 9999.0f : m);
  }

  // ---- crash: driver's head (or chassis centre) touches the ground ----
  bool crashed = false;
  {
    const float hx = HEAD_LX * co - HEAD_LY * si;
    const float hy = HEAD_LX * si + HEAD_LY * co;
    const float wx = carX + hx;
    const float wy = carY + hy;
    if (wy - HEAD_R <= heightAt(wx)) crashed = true;
    if (carY < heightAt(carX) - 1.0f) crashed = true;
  }

  // ---- airborne tracking and flip bonus ----
  if (contacts == 0) {
    if (!wasAirborne) {
      wasAirborne = true;
      airTime = 0.0f;
      airRot = 0.0f;
    }
    airTime += dt;
    airRot += carOmega * dt;
  } else if (wasAirborne) {
    wasAirborne = false;
    lastAirTime = airTime;
    if (!crashed && airTime > 0.25f) {
      const float turn = fabsf(airRot);
      const int flips = (int)((turn + 0.55f) / TWO_PI_F);
      if (flips > 0) {
        const uint32_t gained = (uint32_t)flips * (uint32_t)FLIP_BONUS;
        flipBonus += gained;
        events |= EV_FLIP;
        char msg[24];
        if (flips == 1) {
          snprintf(msg, sizeof(msg), "%s +%u",
                   (airRot > 0.0f) ? "BACKFLIP" : "FRONTFLIP", (unsigned)gained);
        } else if (flips == 2) {
          snprintf(msg, sizeof(msg), "DOUBLE FLIP +%u", (unsigned)gained);
        } else {
          snprintf(msg, sizeof(msg), "MEGA FLIP +%u", (unsigned)gained);
        }
        addBanner(msg);
      }
    }
    airTime = 0.0f;
    airRot = 0.0f;
  }

  if (crashed) {
    endRun(END_CRASH);
    return;
  }

  // ---- fuel burn ----
  const float burn = FUEL_IDLE + ((gas && fuel > 0.0f) ? FUEL_GAS : 0.0f);
  fuel -= burn * dt;
  if (fuel <= 0.0f) {
    fuel = 0.0f;
    if (!fuelEmptyAnnounced) {
      fuelEmptyAnnounced = true;
      events |= EV_NO_FUEL;
    }
    if (speed() < 14.0f) fuelStopTimer += dt;
    else fuelStopTimer = 0.0f;
    if (fuelStopTimer > 0.85f) {
      endRun(END_FUEL);
      return;
    }
  } else {
    fuelStopTimer = 0.0f;
    if (fuel < FUEL_LOW_LEVEL && !fuelLowAnnounced) {
      fuelLowAnnounced = true;
      events |= EV_FUEL_LOW;
      addBanner("LOW FUEL!", 1.2f);
    }
  }

  // ---- dust from the rear wheel under power ----
  if (contacts > 0 && gas && canDrive && fabsf(carVX) > 30.0f) {
    dustTimer -= dt;
    if (dustTimer <= 0.0f) {
      dustTimer = 0.055f;
      const float side = (rng() & 1u) ? 1.0f : -1.0f;
      spawnParticle(wheels[0].x - side * 2.0f, wheels[0].y - WHEEL_R - 1.0f,
                    -carVX * 0.12f + randRange(-14.0f, 14.0f),
                    randRange(12.0f, 36.0f),
                    randRange(0.22f, 0.42f), PART_DUST);
    }
  } else {
    dustTimer = 0.0f;
  }
}

void Game::updateCamera(float dt) {
  const float look = clampf(carVX * 0.055f, -6.0f, 12.0f);
  const float targetX = carX - 44.0f + look;
  const float targetY = 0.80f * (carY - 12.5f) +
                        0.20f * (heightAt(carX + 36.0f) - 0.5f);
  const float kx = 1.0f - expf(-8.0f * dt);
  const float ky = 1.0f - expf(-5.5f * dt);
  camX += (targetX - camX) * kx;
  camY += (targetY - camY) * ky;
}

// ---------------------------------------------------------------------------
// Per-frame update
// ---------------------------------------------------------------------------
void Game::update(float frameDt, Input in) {
  if (frameDt <= 0.0f) return;
  if (frameDt > 0.05f) frameDt = 0.05f;

  time += frameDt;
  input = in;
  if (bannerTime > 0.0f) {
    bannerTime -= frameDt;
    if (bannerTime <= 0.0f) banner[0] = '\0';
  }
  if (carHintTime > 0.0f) {
    carHintTime -= frameDt;
    if (carHintTime < 0.0f) carHintTime = 0.0f;
  }

  if (state == PLAYING) {
    ensureTerrain(carX + 460.0f);
    accumulator += frameDt;
    int steps = 0;
    while (accumulator >= FIXED_DT && steps < 10) {
      stepPhysics(FIXED_DT, in);
      accumulator -= FIXED_DT;
      steps++;
      if (state != PLAYING) break;
    }
    if (steps == 10) accumulator = 0.0f;
    if (state == PLAYING) {
      collectPickups();
      cleanupPickups();
      fillPickups(carX + 340.0f);
    }
  } else if (state == WRECKED) {
    overTimer += frameDt;
    if (overTimer >= WRECK_HOLD) {
      state = GAME_OVER;
      overTimer = 0.0f;
    }
  }

  updateParticles(frameDt);
  if (state != TITLE) updateCamera(frameDt);
  ensureTerrain(camX + (float)SCREEN_W + 56.0f);
}

uint16_t Game::takeEvents() {
  const uint16_t e = events;
  events = 0;
  return e;
}

} // namespace hc

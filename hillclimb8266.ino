/*
  HILL DASH - a Hill Climb Racing style game for ESP8266 + 128x64 SSD1306 OLED.

  Wiring (NodeMCU / Wemos D1 mini labels):
    OLED SDA -> D2 (GPIO4)      OLED SCL -> D1 (GPIO5)
    GAS      -> D5 (GPIO14) -> GND      (other side of the push button)
    BRAKE    -> D6 (GPIO12) -> GND      (other side of the push button)
    BUZZER   -> D7 (GPIO13) -> GND      (optional; + to D7, - to GND)

  Controls:
    TITLE / GAME OVER : GAS = start / retry, BRAKE = change car (BUGGY / MONSTER / RALLY)
    On the ground     : GAS = accelerate, BRAKE = brake / reverse
    In the air        : GAS = rotate nose up (backflip), BRAKE = rotate nose down

  Libraries: Adafruit GFX Library, Adafruit SSD1306 (install via Library Manager).
  Board: NodeMCU 1.0 (ESP-12E Module) or LOLIN(WEMOS) D1 R2 & mini.
*/
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>


#include <math.h>
#include <stdio.h>
#include <string.h>
#include <EEPROM.h>



// ===========================================================================
//  CONFIGURATION
// ===========================================================================


// ---------------------------------------------------------------------------
// Pin map (written as ESP8266 GPIO numbers, with the NodeMCU / D1 mini label)
// ---------------------------------------------------------------------------
constexpr uint8_t PIN_OLED_SDA = 4;   // D2  -> OLED SDA
constexpr uint8_t PIN_OLED_SCL = 5;   // D1  -> OLED SCL
constexpr uint8_t PIN_GAS      = 14;  // D5  -> Gas button   -> GND
constexpr uint8_t PIN_BRAKE    = 12;  // D6  -> Brake button -> GND
constexpr uint8_t PIN_BUZZER   = 13;  // D7  -> Buzzer (+)   -> GND

// D5 (GPIO14) and D6 (GPIO12) are not boot-strapping pins on NodeMCU / D1 mini,
// so holding either button during reset is safe.

// ---------------------------------------------------------------------------
// OLED
// ---------------------------------------------------------------------------
constexpr uint8_t  OLED_ADDR_PRIMARY   = 0x3C;  // most 0.96" SSD1306 modules
constexpr uint8_t  OLED_ADDR_ALT       = 0x3D;  // some modules have this address
constexpr uint32_t I2C_CLOCK_HZ        = 400000;
constexpr uint8_t  OLED_CONTRAST       = 0xCF;  // 0x00..0xFF

// ---------------------------------------------------------------------------
// Controls / timing
// ---------------------------------------------------------------------------
constexpr uint8_t  BUTTON_DEBOUNCE_MS    = 20;   // stable time before a press counts
constexpr uint32_t GAME_OVER_LOCKOUT_MS  = 450;  // ignore GAS right after results appear

// ---------------------------------------------------------------------------
// Buzzer (optional)
//   BUZZER_ENABLED 0        : no buzzer fitted
//   BUZZER_PASSIVE 1        : passive piezo buzzer (uses tone())        <- default
//   BUZZER_PASSIVE 0        : active buzzer / buzzer module (on-off beeps)
//   BUZZER_ACTIVE_LOW 1     : active buzzer that beeps when the pin is LOW
// ---------------------------------------------------------------------------
#define BUZZER_ENABLED    1
#define BUZZER_PASSIVE    1
#define BUZZER_ACTIVE_LOW 0


// ===========================================================================
//  GAME SIMULATION (no Arduino dependencies)
// ===========================================================================
namespace hc {

constexpr int   SCREEN_W = 128;
constexpr int   SCREEN_H = 64;
constexpr float PX_PER_M = 10.0f;

// ---------------------------------------------------------------------------
// Game feel (tweak these if you want to change the handling)
// ---------------------------------------------------------------------------
constexpr float GRAVITY          = 700.0f;  // px/s^2 while wheels are on the ground
constexpr float GRAVITY_AIR      = 185.0f;  // px/s^2 while airborne (floaty jumps)
constexpr float FIXED_DT         = 1.0f / 200.0f;
constexpr float INERTIA          = 130.0f;  // chassis moment of inertia
constexpr float WHEEL_R          = 4.5f;    // physical wheel radius
constexpr float REST_LEN         = 4.0f;    // suspension length at rest
constexpr float SUSP_TRAVEL      = 4.0f;    // travel before bump-stop
constexpr float SPRING_K         = 2400.0f;
constexpr float SPRING_DAMP      = 48.0f;
constexpr float BUMP_K           = 9000.0f;
constexpr float MU               = 1.15f;   // tyre grip
constexpr float ENGINE_FORCE     = 615.0f;  // total drive force (4WD split below)
constexpr float BRAKE_FORCE      = 800.0f;
constexpr float REVERSE_FORCE    = 380.0f;
constexpr float DRAG             = 0.0128f;  // quadratic drag, sets top speed
constexpr float AIR_TORQUE_GAS   = 23.0f;   // rad/s^2 nose-up pitch with gas in the air (floaty, weighty)
constexpr float AIR_TORQUE_BRAKE = 25.0f;   // rad/s^2 nose-down pitch with brake in the air
constexpr float ENGINE_TILT_TORQUE = 760.0f;  // gentle wheelie torque on the ground
constexpr float BRAKE_TILT_TORQUE  = 1000.0f; // nose-dive under braking
constexpr float REVERSE_TILT_TORQUE = 420.0f;
constexpr float ANG_DAMP_GROUND  = 2.2f;    // 1/s
constexpr float ANG_DAMP_AIR     = 0.35f;   // 1/s
constexpr float MAX_OMEGA        = 8.5f;    // rad/s spin limit (keeps flips slow and avoids tunnelling)
constexpr float FLIP_BONUS       = 200.0f;
constexpr float FUEL_IDLE        = 1.15f;   // % per second
constexpr float FUEL_GAS         = 0.85f;   // extra % per second while on gas
constexpr float FUEL_CAN_GAIN    = 30.0f;
constexpr float FUEL_LOW_LEVEL   = 22.0f;   // "LOW FUEL!" warning threshold
constexpr float CAM_BASE_Y       = 52.0f;   // screen row that maps to camY

constexpr float WHEEL_MOUNT_X[2] = { -9.0f, 9.0f }; // rear, front
constexpr float WHEEL_MOUNT_Y    = -4.0f;
constexpr float WHEEL_BIAS[2]    = { 0.48f, 0.52f };
constexpr float HEAD_LX          = 0.6f;
constexpr float HEAD_LY          = 10.6f;
constexpr float HEAD_R           = 2.5f;    // collision radius (visual is 3)

constexpr float START_X          = 24.0f;
constexpr float START_FLAT       = 84.0f;
constexpr float WRECK_HOLD       = 0.70f;

constexpr int   TERRAIN_N        = 512;     // power of two, 4 px per sample
constexpr float TERRAIN_STEP     = 4.0f;
constexpr int   MAX_PICKUPS      = 28;
constexpr int   MAX_PARTICLES    = 24;

enum State : uint8_t { TITLE, PLAYING, WRECKED, GAME_OVER };
enum EndReason : uint8_t { END_NONE, END_CRASH, END_FUEL };
enum PickupType : uint8_t { PICKUP_NONE = 0, PICKUP_COIN = 1, PICKUP_FUEL = 2 };
enum ParticleKind : uint8_t { PART_DUST = 0, PART_SPARK = 1, PART_DEBRIS = 2 };

enum EventBits : uint16_t {
  EV_COIN     = 1u << 0,
  EV_FUEL     = 1u << 1,
  EV_FLIP     = 1u << 2,
  EV_CRASH    = 1u << 3,
  EV_FUEL_LOW = 1u << 4,
  EV_NO_FUEL  = 1u << 5
};

// ---------------------------------------------------------------------------
// Cars (cycle with BRAKE on the title / results screen)
// ---------------------------------------------------------------------------
enum CarId : uint8_t { CAR_BUGGY = 0, CAR_MONSTER = 1, CAR_RALLY = 2, CAR_COUNT = 3 };

struct CarSpec {
  const char* name;
  float engine;     // multiplier on ENGINE_FORCE
  float brake;      // multiplier on BRAKE_FORCE / REVERSE_FORCE
  float grip;       // multiplier on MU
  float drag;       // multiplier on DRAG (higher = lower top speed)
  float airTorque;  // multiplier on AIR_TORQUE_GAS / AIR_TORQUE_BRAKE
  float tilt;       // multiplier on ground wheelie / nose-dive torques
  uint8_t wheelR;   // visual wheel radius in pixels
  bool chunky;      // solid off-road tyres (monster truck)
};

const CarSpec& carSpec(uint8_t idx);

struct Input {
  bool gas;
  bool brake;
};

struct Wheel {
  float x, y;            // wheel centre (world)
  float mountX, mountY;  // suspension top (world)
  float spin;            // accumulated visual spin (radians, clockwise positive)
  bool contact;
};

struct Pickup {
  float x, y;
  uint8_t type;
  bool active;
};

struct Particle {
  float x, y, vx, vy;
  float life, maxLife;
  uint8_t kind;
  bool active;
};

class Game {
public:
  // ---- public state (read by renderer, main sketch and tests) ----
  State state = TITLE;
  EndReason endReason = END_NONE;
  Input input = { false, false };

  // car
  float carX = 0, carY = 0, carVX = 0, carVY = 0;
  float carAngle = 0, carOmega = 0;
  Wheel wheels[2] = {};

  // run stats
  float fuel = 100.0f;
  uint16_t distanceM = 0;
  uint16_t coins = 0;
  uint32_t flipBonus = 0;
  float airTime = 0;       // time spent in the current jump
  float lastAirTime = 0;
  float overTimer = 0;
  float time = 0;          // animation / total run clock

  uint16_t bestM = 0;
  bool newBest = false;

  // selected car (kept across runs; saved to EEPROM by the sketch)
  uint8_t carIndex = CAR_BUGGY;
  float carHintTime = 0.0f;  // briefly shows the car name on the results panel

  // camera
  float camX = 0, camY = 0;

  // world items
  Pickup pickups[MAX_PICKUPS] = {};
  Particle particles[MAX_PARTICLES] = {};
  char banner[24] = {};
  float bannerTime = 0;

  // ---- API ----
  void begin(uint32_t seed, uint16_t savedBest);
  void startRun(uint32_t seed);
  void update(float frameDt, Input in);
  uint16_t takeEvents();
  void selectCar(uint8_t idx);
  void cycleCar();
  const CarSpec& spec() const { return carSpec(carIndex); }
  uint16_t score() const { return (uint32_t)distanceM + (uint32_t)coins * 10u + flipBonus; }
  bool grounded() const { return wheels[0].contact || wheels[1].contact; }
  float speed() const;
  float heightAt(float x) const;

private:
  // rng
  uint32_t rngState = 1;
  uint32_t rng();
  float rand01();
  float randRange(float a, float b);
  int randInt(int a, int b);

  // terrain (ring buffer, generated left to right)
  float terrain[TERRAIN_N] = {};
  uint32_t terrainGen = 0;
  bool segActive = false;
  uint32_t segStart = 0, segEnd = 0;
  float segH0 = 0, segH1 = 0, segM0 = 0, segM1 = 0;
  uint8_t featureMode = 0; // 0 = free rolling, 1 = drop/crest after a ramp,
                           // 2 = landing run-out, 5 = valley run-out,
                           // 3 = whoop chain, 4 = climb/descent chain
  uint8_t jumpKind = 0;    // 0 = drop-off jump, 1 = tabletop
  int jumpCountdown = 5;
  int jumpsDone = 0;
  uint8_t terrainZone = 0; // current terrain style (rolling / hills / jumps / whoops / mixed)
  uint32_t zoneEnd = 0;    // terrain sample index where the current zone ends
  uint8_t chainLeft = 0;   // remaining segments in a whoop / climb chain
  int8_t chainSign = 0;    // slope direction of the current chain
  float terrainBase = 0;   // slow-moving height baseline the steering follows
  void resetTerrain();
  void ensureTerrain(float x);
  void startSegment();
  float difficultyAt(float x) const;

  // pickups
  float coinSpawnX = 0, fuelSpawnX = 0;
  void fillPickups(float ahead);
  void collectPickups();
  void cleanupPickups();
  bool addPickup(float x, float y, uint8_t type);
  int activePickupCount() const;

  // particles
  void spawnParticle(float x, float y, float vx, float vy, float life, uint8_t kind);
  void burst(float x, float y, int count, uint8_t kind);
  void updateParticles(float dt);
  float dustTimer = 0;

  // physics
  float accumulator = 0;
  bool wasAirborne = false;
  float airRot = 0;
  float fuelStopTimer = 0;
  bool fuelEmptyAnnounced = false;
  bool fuelLowAnnounced = false;
  uint16_t events = 0;
  float engineForceNow = 0; // for sound / debug

  void resetRun(uint32_t seed);
  void stepPhysics(float dt, Input in);
  void updateCamera(float dt);
  void endRun(EndReason why);
  void addBanner(const char* text, float seconds = 1.35f);
};

} // namespace hc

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


// ===========================================================================
//  RENDERER (Adafruit_GFX / Adafruit_SSD1306)
// ===========================================================================



class Renderer {
public:
  explicit Renderer(Adafruit_SSD1306& display) : gfx(display) {}

  // Draw one full frame into the display buffer (does not call display()).
  void draw(const hc::Game& g);

private:
  Adafruit_SSD1306& gfx;
  float camX_ = 0.0f, camY_ = 0.0f;
  int shakeX_ = 0, shakeY_ = 0;

  // World -> screen pixel helpers.
  int px(float worldX) const;
  int py(float worldY) const;
  void worldPoint(const hc::Game& g, float lx, float ly, float& wx, float& wy) const;

  // Scene layers.
  void beginCamera(const hc::Game& g);
  void drawSky(const hc::Game& g);
  void drawTerrain(const hc::Game& g);
  void drawPickups(const hc::Game& g);
  void drawParticles(const hc::Game& g);
  void drawCar(const hc::Game& g);
  void drawHud(const hc::Game& g);
  void drawBanner(const hc::Game& g);

  // Screens / overlays.
  void drawTitle(const hc::Game& g);
  void drawWrecked(const hc::Game& g);
  void drawGameOver(const hc::Game& g);

  // Drawing helpers.
  void textFg(const char* s, int x, int y, uint8_t size, uint16_t color);
  void text(const char* s, int x, int y, uint8_t size = 1);
  void textCentered(const char* s, int y, uint8_t size = 1);
  void textRight(const char* s, int xRight, int y, uint8_t size = 1, uint16_t color = WHITE);
  void fillPolyScreen(const int16_t* xs, const int16_t* ys, int n, uint16_t color);
  void fillPolyLocal(const hc::Game& g, const float* pts, int n, uint16_t color);
  void lineLocal(const hc::Game& g, float x0, float y0, float x1, float y1, uint16_t color);
  void fillCircleLocal(const hc::Game& g, float lx, float ly, float r, uint16_t color);
  void drawCircleLocal(const hc::Game& g, float lx, float ly, float r, uint16_t color);

  // Small world-space item painters (drawn on the world camera).
  void drawCoinAt(float wx, float wy, const hc::Game& g);
  void drawFuelAt(float wx, float wy, const hc::Game& g);
  void drawWheel(float wx, float wy, float spin, uint8_t radius, bool chunky);
  void drawMiniCan(int x, int y);
};

using namespace hc;

namespace {
constexpr float R_PI_F = 3.14159265358979f;

inline int riround(float v) { return (int)floorf(v + 0.5f); }
inline float rclampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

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
    float k = 1.0f - rclampf(g.overTimer / WRECK_HOLD, 0.0f, 1.0f);
    int amp = 1 + (int)(2.5f * k);
    int ph = (int)(g.time * 95.0f);
    shakeX_ = (ph & 1) ? amp : -amp;
    shakeY_ = (ph & 2) ? amp : -amp;
  }
}

int Renderer::px(float worldX) const {
  return riround(worldX - camX_) + shakeX_;
}

int Renderer::py(float worldY) const {
  return riround((float)CAM_BASE_Y - (worldY - camY_)) + shakeY_;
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
  gfx.fillCircle(px(wx), py(wy), riround(r), color);
}

void Renderer::drawCircleLocal(const Game& g, float lx, float ly, float r, uint16_t color) {
  float wx, wy;
  worldPoint(g, lx, ly, wx, wy);
  gfx.drawCircle(px(wx), py(wy), riround(r), color);
}

// ---------------------------------------------------------------------------
// Sky: sun, drifting clouds, two parallax hill layers
// ---------------------------------------------------------------------------
void Renderer::drawSky(const Game& g) {
  // Sun with slowly turning rays.
  const int sunX = 110, sunY = 12, sunR = 4;
  gfx.fillCircle(sunX, sunY, sunR, WHITE);
  for (int i = 0; i < 8; i++) {
    float a = (float)i * (R_PI_F / 4.0f) + g.time * 0.25f;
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
    int yFar = riround(hFar);
    if (((int)floorf(wxFar / 3.0f) & 1) == 0) gfx.drawPixel(x, yFar, WHITE);

    float wxNear = camX_ * 0.38f + (float)x;
    float hNear = 48.0f + 6.0f * sinf(wxNear * 0.115f + 0.6f) + 2.0f * sinf(wxNear * 0.050f);
    int yNear = riround(hNear);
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
    int row = riround(r);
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
      float a = spin + (float)k * (R_PI_F * 0.25f);
      float c = cosf(a), s = sinf(a);
      int x0 = cx + riround(c * (float)(r - 1));
      int y0 = cy + riround(s * (float)(r - 1));
      int x1 = cx + riround(c * (float)(r + 1));
      int y1 = cy + riround(s * (float)(r + 1));
      gfx.drawLine(x0, y0, x1, y1, WHITE);
    }
  }

  // Spokes rotate with the wheel.
  const float rIn = chunky ? 1.8f : (r <= 4 ? 1.0f : 1.6f);
  const float rOut = (float)r - (chunky ? 2.0f : 1.0f);
  for (int k = 0; k < 4; k++) {
    float a = spin + (float)k * (R_PI_F * 0.5f);
    int x0 = cx + riround(cosf(a) * rIn);
    int y0 = cy + riround(sinf(a) * rIn);
    int x1 = cx + riround(cosf(a) * rOut);
    int y1 = cy + riround(sinf(a) * rOut);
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
  int fillW = riround(rclampf(g.fuel, 0.0f, 100.0f) * 0.37f);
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


//  BUZZER (non-blocking note sequencer)
// ===========================================================================


class Buzzer {
public:
  void begin();
  void update();
  void stop();

  void playCoin();
  void playFuel();
  void playFlip();
  void playCrash();
  void playLowFuel();
  void playNoFuel();
  void playStart();
  void playSelect();

  bool busy() const { return playing_; }

  struct Note {
    uint16_t freq;  // Hz, 0 = rest
    uint16_t dur;   // ms the note is held
    uint16_t gap;   // ms of silence after the note
  };

private:
  const Note* seq_ = nullptr;
  uint8_t count_ = 0;
  uint8_t idx_ = 0;
  uint8_t priority_ = 0;
  bool playing_ = false;
  bool noteOn_ = false;
  uint32_t noteStartMs_ = 0;

  void start(const Note* seq, uint8_t count, uint8_t priority);
  void startNote();
  void hwOn(uint16_t freq);
  void hwOff();
};

namespace {

// Priorities: higher priority sounds may interrupt lower priority ones.
constexpr uint8_t PRIO_COIN  = 0;
constexpr uint8_t PRIO_LOW   = 1;
constexpr uint8_t PRIO_FUEL  = 2;
constexpr uint8_t PRIO_START = 2;
constexpr uint8_t PRIO_FLIP  = 3;
constexpr uint8_t PRIO_END   = 4;

// Note tables (Hz, hold ms, gap ms). Kept in flash on ESP8266.
const Buzzer::Note SEQ_COIN[] PROGMEM = {
  { 1568, 45, 10 },
  { 2093, 75,  0 }
};
const Buzzer::Note SEQ_FUEL[] PROGMEM = {
  { 1047, 55, 10 },
  { 1319, 55, 10 },
  { 1568, 95,  0 }
};
const Buzzer::Note SEQ_FLIP[] PROGMEM = {
  { 1319, 55, 10 },
  { 1568, 55, 10 },
  { 2093, 55, 10 },
  { 2637, 140, 0 }
};
const Buzzer::Note SEQ_CRASH[] PROGMEM = {
  { 220, 90, 10 },
  { 165, 110, 10 },
  { 110, 150, 10 },
  {  82, 260,  0 }
};
const Buzzer::Note SEQ_LOW[] PROGMEM = {
  { 880, 90, 70 },
  { 660, 100, 0 }
};
const Buzzer::Note SEQ_NOFUEL[] PROGMEM = {
  { 392, 140, 15 },
  { 294, 140, 15 },
  { 196, 280,  0 }
};
const Buzzer::Note SEQ_START[] PROGMEM = {
  {  523, 60, 10 },
  {  659, 60, 10 },
  {  784, 60, 10 },
  { 1047, 150, 0 }
};
const Buzzer::Note SEQ_SELECT[] PROGMEM = {
  {  784, 35, 10 },
  { 1175, 55,  0 }
};

} // namespace

void Buzzer::begin() {
  playing_ = false;
  noteOn_ = false;
#if BUZZER_ENABLED
  pinMode(PIN_BUZZER, OUTPUT);
  hwOff();
#endif
}

void Buzzer::hwOn(uint16_t freq) {
#if BUZZER_ENABLED
#if BUZZER_PASSIVE
  if (freq > 0) tone(PIN_BUZZER, freq);
#else
  if (freq > 0) digitalWrite(PIN_BUZZER, BUZZER_ACTIVE_LOW ? LOW : HIGH);
#endif
#else
  (void)freq;
#endif
}

void Buzzer::hwOff() {
#if BUZZER_ENABLED
#if BUZZER_PASSIVE
  noTone(PIN_BUZZER);
  digitalWrite(PIN_BUZZER, LOW);
#else
  digitalWrite(PIN_BUZZER, BUZZER_ACTIVE_LOW ? HIGH : LOW);
#endif
#endif
}

void Buzzer::stop() {
  hwOff();
  playing_ = false;
  noteOn_ = false;
  priority_ = 0;
  idx_ = 0;
  count_ = 0;
}

void Buzzer::start(const Buzzer::Note* seq, uint8_t count, uint8_t priority) {
#if BUZZER_ENABLED
  // A higher-priority jingle (crash, flip) may cut off a lower one; a low
  // priority blip (coin) never interrupts what is already playing.
  if (playing_ && priority < priority_) return;
  seq_ = seq;
  count_ = count;
  idx_ = 0;
  priority_ = priority;
  playing_ = true;
  noteOn_ = false;
  hwOff();
  startNote();
#else
  (void)seq; (void)count; (void)priority;
#endif
}

void Buzzer::startNote() {
  const uint16_t freq = pgm_read_word(&seq_[idx_].freq);
  noteOn_ = true;
  noteStartMs_ = millis();
  hwOff();
  hwOn(freq);
}

void Buzzer::update() {
  if (!playing_) return;
  const uint32_t elapsed = millis() - noteStartMs_;
  const uint16_t dur = pgm_read_word(&seq_[idx_].dur);
  const uint16_t gap = pgm_read_word(&seq_[idx_].gap);
  if (noteOn_) {
    if (elapsed >= dur) {
      hwOff();
      noteOn_ = false;
    }
  } else if (elapsed >= (uint32_t)dur + gap) {
    idx_++;
    if (idx_ >= count_) {
      playing_ = false;
      priority_ = 0;
    } else {
      startNote();
    }
  }
}

void Buzzer::playCoin()    { start(SEQ_COIN,   sizeof(SEQ_COIN) / sizeof(SEQ_COIN[0]),     PRIO_COIN); }
void Buzzer::playFuel()    { start(SEQ_FUEL,   sizeof(SEQ_FUEL) / sizeof(SEQ_FUEL[0]),     PRIO_FUEL); }
void Buzzer::playFlip()    { start(SEQ_FLIP,   sizeof(SEQ_FLIP) / sizeof(SEQ_FLIP[0]),     PRIO_FLIP); }
void Buzzer::playCrash()   { start(SEQ_CRASH,  sizeof(SEQ_CRASH) / sizeof(SEQ_CRASH[0]),   PRIO_END); }
void Buzzer::playLowFuel() { start(SEQ_LOW,    sizeof(SEQ_LOW) / sizeof(SEQ_LOW[0]),       PRIO_LOW); }
void Buzzer::playNoFuel()  { start(SEQ_NOFUEL, sizeof(SEQ_NOFUEL) / sizeof(SEQ_NOFUEL[0]), PRIO_END); }
void Buzzer::playStart()   { start(SEQ_START,  sizeof(SEQ_START) / sizeof(SEQ_START[0]),   PRIO_START); }
void Buzzer::playSelect()  { start(SEQ_SELECT, sizeof(SEQ_SELECT) / sizeof(SEQ_SELECT[0]), PRIO_COIN); }


// ===========================================================================
//  STORAGE (best distance + selected car in EEPROM)
// ===========================================================================


class Storage {
public:
  void begin();
  void load(uint16_t& bestMeters, uint8_t& carIndex);
  void saveBest(uint16_t meters, uint8_t carIndex);
  void saveCar(uint8_t carIndex, uint16_t bestMeters);

private:
  uint16_t cachedBest_ = 0;
  uint8_t cachedCar_ = 0;
  bool loaded_ = false;
  void writeRecord(uint16_t meters, uint8_t carIndex);
};

namespace {
constexpr int     EEPROM_BYTES = 16;
constexpr int     RECORD_LEN   = 7;
constexpr uint8_t MAGIC0       = 'H';
constexpr uint8_t MAGIC1       = 'D';
constexpr uint8_t RECORD_VER     = 2;  // v2: byte 3 stores the selected car
constexpr uint8_t RECORD_VER_V1  = 1;  // v1: byte 3 unused (still readable)

uint8_t recordChecksum(const uint8_t* b, int n) {
  uint8_t s = 0xA5;
  for (int i = 0; i < n; i++) {
    s = (uint8_t)(((s << 1) | (s >> 7)) ^ b[i]);
  }
  return s;
}
} // namespace

void Storage::begin() {
  EEPROM.begin(EEPROM_BYTES);
  loaded_ = false;
  cachedBest_ = 0;
  cachedCar_ = 0;
}

void Storage::load(uint16_t& bestMeters, uint8_t& carIndex) {
  uint8_t b[RECORD_LEN];
  for (int i = 0; i < RECORD_LEN; i++) b[i] = EEPROM.read(i);
  uint16_t v = 0;
  uint8_t car = 0;
  if (b[0] == MAGIC0 && b[1] == MAGIC1 &&
      (b[2] == RECORD_VER || b[2] == RECORD_VER_V1) &&
      recordChecksum(b, RECORD_LEN - 1) == b[RECORD_LEN - 1]) {
    v = (uint16_t)b[4] | ((uint16_t)b[5] << 8);
    if (v > 60000) v = 0;  // corrupted value guard
    if (b[2] == RECORD_VER && b[3] < CAR_COUNT) car = b[3];
  }
  cachedBest_ = v;
  cachedCar_ = car;
  loaded_ = true;
  bestMeters = v;
  carIndex = car;
}

void Storage::writeRecord(uint16_t meters, uint8_t carIndex) {
  uint8_t b[RECORD_LEN];
  b[0] = MAGIC0;
  b[1] = MAGIC1;
  b[2] = RECORD_VER;
  b[3] = carIndex;
  b[4] = (uint8_t)(meters & 0xFF);
  b[5] = (uint8_t)(meters >> 8);
  b[6] = recordChecksum(b, RECORD_LEN - 1);

  for (int i = 0; i < RECORD_LEN; i++) EEPROM.write(i, b[i]);
  if (EEPROM.commit()) {
    cachedBest_ = meters;
    cachedCar_ = carIndex;
    loaded_ = true;
  }
}

void Storage::saveBest(uint16_t meters, uint8_t carIndex) {
  if (meters == 0) return;
  if (loaded_ && meters <= cachedBest_ && carIndex == cachedCar_) return;  // nothing new
  writeRecord(meters, carIndex);
}

void Storage::saveCar(uint8_t carIndex, uint16_t bestMeters) {
  if (carIndex >= CAR_COUNT) carIndex = 0;
  const uint16_t best = (bestMeters > cachedBest_) ? bestMeters : cachedBest_;
  if (loaded_ && cachedCar_ == carIndex && cachedBest_ == best) return;
  writeRecord(best, carIndex);
}


// ===========================================================================
//  ARDUINO SKETCH: display, buttons, main loop
// ===========================================================================

using namespace hc;

namespace {

Adafruit_SSD1306 display(SCREEN_W, SCREEN_H, &Wire, -1);
Game game;
Renderer renderer(display);
Buzzer buzzer;
Storage store;

// ---------------------------------------------------------------------------
// Debounced push buttons (wired to GND, INPUT_PULLUP, pressed = LOW)
// ---------------------------------------------------------------------------
struct Button {
  uint8_t pin = 0;
  bool stable = false;     // debounced state, true = pressed
  bool raw = false;        // last raw reading
  uint32_t rawChangeMs = 0;

  void begin(uint8_t p) {
    pin = p;
    pinMode(pin, INPUT_PULLUP);
    raw = stable = (digitalRead(pin) == LOW);
    rawChangeMs = millis();
  }

  void update(uint32_t nowMs) {
    const bool nowRaw = (digitalRead(pin) == LOW);
    if (nowRaw != raw) {
      raw = nowRaw;
      rawChangeMs = nowMs;
    } else if (stable != raw && (uint32_t)(nowMs - rawChangeMs) >= BUTTON_DEBOUNCE_MS) {
      stable = raw;
    }
  }
};

Button btnGas;
Button btnBrake;

uint32_t runCounter = 0;
State prevState = TITLE;
uint32_t gameOverAtMs = 0;
bool gasWasDown = false;
bool brakeWasDown = false;

uint32_t makeSeed() {
  runCounter++;
  uint32_t s = (uint32_t)micros();
  s ^= (uint32_t)ESP.getCycleCount() * 2654435761u;
  s ^= runCounter * 0x9E3779B9u;
  s ^= (uint32_t)analogRead(A0) << 16;   // harmless ADC noise (pin may float)
  if (s == 0) s = 0x6D2B79F5u;
  return s;
}

uint8_t detectOledAddress() {
  const uint8_t candidates[2] = { OLED_ADDR_PRIMARY, OLED_ADDR_ALT };
  for (uint8_t i = 0; i < 2; i++) {
    Wire.beginTransmission(candidates[i]);
    if (Wire.endTransmission() == 0) return candidates[i];
  }
  return OLED_ADDR_PRIMARY;  // not found: still try the common address
}

void handleEvents(uint16_t ev) {
  if (ev & (EV_CRASH | EV_NO_FUEL)) {
    // End-of-run sounds take priority over pickups collected on the same frame.
    if (ev & EV_CRASH) buzzer.playCrash();
    else buzzer.playNoFuel();
    if (ev & EV_FUEL_LOW) { /* crash already covers it */ }
    return;
  }
  if (ev & EV_FLIP) {
    buzzer.playFlip();
    return;
  }
  if (ev & EV_FUEL_LOW) buzzer.playLowFuel();
  if (ev & EV_FUEL) buzzer.playFuel();
  if (ev & EV_COIN) buzzer.playCoin();
}

} // namespace

void setup() {
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);

  btnGas.begin(PIN_GAS);
  btnBrake.begin(PIN_BRAKE);
  buzzer.begin();

  Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL);
  Wire.setClock(I2C_CLOCK_HZ);
  const uint8_t addr = detectOledAddress();
  // Wire is already running (periphBegin=false) and the module has no reset pin.
  const bool oledOk = display.begin(SSD1306_SWITCHCAPVCC, addr, false, false);
  if (oledOk) {
    // Adafruit_SSD1306 has no public setContrast(); send the command directly.
    display.ssd1306_command(SSD1306_SETCONTRAST);
    display.ssd1306_command(OLED_CONTRAST);
    display.clearDisplay();
    display.display();
  }

  store.begin();
  uint16_t best = 0;
  uint8_t savedCar = 0;
  store.load(best, savedCar);
  game.begin(makeSeed(), best);
  game.selectCar(savedCar);
  game.carHintTime = 0.0f;  // no badge flash on boot

  prevState = game.state;
  gasWasDown = btnGas.stable;
  brakeWasDown = btnBrake.stable;
  gameOverAtMs = millis();
  display.clearDisplay();
  renderer.draw(game);
  display.display();
}

void loop() {
  static uint32_t lastFrameUs = micros();

  const uint32_t nowMs = millis();
  btnGas.update(nowMs);
  btnBrake.update(nowMs);

  // ---- state transitions: GAS starts / retries, BRAKE picks a car ----
  const bool gasPressedEdge = btnGas.stable && !gasWasDown;
  gasWasDown = btnGas.stable;
  const bool brakePressedEdge = btnBrake.stable && !brakeWasDown;
  brakeWasDown = btnBrake.stable;

  if (game.state == TITLE) {
    if (brakePressedEdge) {
      game.cycleCar();
      store.saveCar(game.carIndex, game.bestM);
      buzzer.playSelect();
    }
    if (gasPressedEdge) {
      game.startRun(makeSeed());
      gameOverAtMs = nowMs;
      buzzer.playStart();
    }
  } else if (game.state == GAME_OVER) {
    const bool unlocked = (uint32_t)(nowMs - gameOverAtMs) >= GAME_OVER_LOCKOUT_MS;
    if (brakePressedEdge) {
      game.cycleCar();
      store.saveCar(game.carIndex, game.bestM);
      buzzer.playSelect();
    }
    if (gasPressedEdge && unlocked) {
      game.startRun(makeSeed());
      gameOverAtMs = nowMs;
      buzzer.playStart();
    }
  }

  // ---- fixed-ish timestep from micros() ----
  const uint32_t nowUs = micros();
  float dt = (float)(uint32_t)(nowUs - lastFrameUs) * 1e-6f;
  lastFrameUs = nowUs;
  if (dt < 0.0f) dt = 0.0f;
  if (dt > 0.05f) dt = 0.05f;

  Input in = { false, false };
  if (game.state == PLAYING) {
    in.gas = btnGas.stable;
    in.brake = btnBrake.stable;
  }
  game.update(dt, in);

  // ---- sound events ----
  handleEvents(game.takeEvents());
  buzzer.update();

  // ---- run ended: persist a new best distance right away ----
  if (prevState != game.state) {
    if (game.state == WRECKED) {
      store.saveBest(game.bestM, game.carIndex);
    } else if (game.state == GAME_OVER) {
      gameOverAtMs = nowMs;
      store.saveBest(game.bestM, game.carIndex);
    }
    prevState = game.state;
  }

  // ---- draw ----
  renderer.draw(game);
  display.display();

  yield();  // keep the ESP8266 background tasks (WiFi stack, watchdog) happy
}

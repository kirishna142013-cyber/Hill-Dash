/*
  Hill Dash - game simulation (no Arduino dependencies).
  Units: pixels, seconds, radians. 10 px = 1 metre.
  Host-test copy; the canonical source is the GAME SIMULATION section of hillclimb8266.ino.
*/
#pragma once
#include <stdint.h>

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

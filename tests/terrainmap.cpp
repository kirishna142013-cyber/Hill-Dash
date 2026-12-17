// Temporary terrain strip renderer: runs the smart bot and records the actual
// road profile (one column per 4 px terrain sample) into a 24-bit BMP.
#define private public
#include "game.h"
#undef private
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <vector>
#include <algorithm>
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
static void put32(std::vector<unsigned char>& b, uint32_t v) {
  b.push_back(v & 255); b.push_back((v >> 8) & 255); b.push_back((v >> 16) & 255); b.push_back((v >> 24) & 255);
}
int main(int argc, char** argv) {
  if (argc < 5) { printf("usage: terrainmap <seed> <car> <samples> <out.bmp>\n"); return 1; }
  uint32_t seed = (uint32_t)strtoul(argv[1], nullptr, 0);
  int car = atoi(argv[2]);
  int want = atoi(argv[3]);
  const char* outPath = argv[4];
  Game g; g.begin(seed, 0); g.selectCar((uint8_t)car); g.carHintTime = 0; g.startRun(seed);
  std::vector<float> hs;
  uint32_t lastGen = 0;
  auto harvest = [&]() {
    while (lastGen < g.terrainGen && (int)hs.size() < want) {
      hs.push_back(g.terrain[lastGen & (TERRAIN_N - 1)]);
      lastGen++;
    }
  };
  harvest();
  float t = 0;
  while (g.state == PLAYING && t < 240.0f && (int)hs.size() < want) {
    g.update(1.0f / 60.0f, smartInput(g)); g.takeEvents(); t += 1.0f / 60.0f;
    harvest();
  }
  const int W = (int)hs.size();
  const int H = 240;
  const float vscale = 0.5f; // 2 world px per image px (less vertical exaggeration)
  float sumH = 0; for (float hh : hs) sumH += hh;
  const float meanH = hs.empty() ? 0.0f : sumH / hs.size();
  const int center = 120;   // mean terrain height maps here
  std::vector<unsigned char> img(W * H * 3, 0);
  auto px = [&](int x, int y, unsigned char r, unsigned char gr, unsigned char b) {
    if (x < 0 || x >= W || y < 0 || y >= H) return;
    img[(y * W + x) * 3 + 0] = b; img[(y * W + x) * 3 + 1] = gr; img[(y * W + x) * 3 + 2] = r;
  };
  // background: dark blue sky gradient, ground = brown fill with light crust
  for (int x = 0; x < W; x++) {
    float h = hs[x];
    int gy = center - (int)lroundf((h - meanH) * vscale);
    for (int y = 0; y < H; y++) {
      if (y >= gy) {
        // ground
        unsigned char c = (y == gy) ? 235 : (unsigned char)(70 + ((y * 3 + x) & 15));
        px(x, y, c, (y == gy) ? 235 : (unsigned char)(100 + ((y + x) & 15)), (y == gy) ? 235 : 60);
      } else {
        px(x, y, 12, 18, 30);
      }
    }
    // distance ticks every 25 m (250 px = 62.5 samples -> mark every 25 samples = 10 m)
    if (x % 25 == 0) {
      int gy2 = center - (int)lroundf((h - meanH) * vscale);
      for (int y = gy2 - 5; y < gy2; y++) px(x, y, 90, 180, 255);
    }
  }
  // header: "P6" would be different; write BMP bottom-up
  const int rowPad = (4 - (W * 3) % 4) % 4;
  const int dataSize = (W * 3 + rowPad) * H;
  std::vector<unsigned char> f;
  f.push_back('B'); f.push_back('M');
  put32(f, 54 + dataSize); put32(f, 0); put32(f, 54);
  put32(f, 40); put32(f, W); put32(f, H); f.push_back(1); f.push_back(0);
  f.push_back(24); f.push_back(0);
  put32(f, 0); put32(f, dataSize); put32(f, 2835); put32(f, 2835); put32(f, 0); put32(f, 0);
  for (int y = H - 1; y >= 0; y--) {
    for (int x = 0; x < W; x++) {
      f.push_back(img[(y * W + x) * 3 + 0]);
      f.push_back(img[(y * W + x) * 3 + 1]);
      f.push_back(img[(y * W + x) * 3 + 2]);
    }
    for (int p = 0; p < rowPad; p++) f.push_back(0);
  }
  FILE* fp = fopen(outPath, "wb");
  if (!fp) { printf("cannot write %s\n", outPath); return 1; }
  fwrite(f.data(), 1, f.size(), fp); fclose(fp);
  printf("wrote %s: %d samples (%.0f m), dist=%u m, end=%s\n", outPath, W, W * 4.0f / PX_PER_M,
         g.distanceM, g.state == PLAYING ? "running" : (g.endReason == END_CRASH ? "crash" : "fuel"));
  return 0;
}

#include <cstdio>
#include <cstdlib>
#include "game.h"
using namespace hc;
int main(int argc, char** argv) {
  uint32_t seed = (argc > 1) ? (uint32_t)strtoul(argv[1], nullptr, 0) : 1u;
  int maxx = (argc > 2) ? atoi(argv[2]) : 900;
  Game g; g.begin(seed, 0);
  for (int x = 0; x <= maxx; x += 16) {
    int h = (int)(g.heightAt((float)x) * 10.0f);
    printf("x=%4d y=%6.1f ", x, h / 10.0);
    // crude slope bar
    float s = (g.heightAt((float)x + 2) - g.heightAt((float)x - 2)) * 0.25f;
    int n = (int)(s * 20);
    for (int i = -20; i <= 20; i++) putchar(i == 0 ? '|' : (i == n ? '#' : ' '));
    putchar('\n');
  }
}

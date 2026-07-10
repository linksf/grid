#include <cassert>
#include <cmath>
#include <cstdio>
#include "../firmware/particle_math.h"

static void test_xy_even_row() {
  // y=0 even: left to right
  assert(particleXY(0, 0, 16) == 0);
  assert(particleXY(15, 0, 16) == 15);
}

static void test_xy_odd_row() {
  // y=1 odd: right to left
  assert(particleXY(0, 1, 16) == 31);   // 1*16 + (15-0)
  assert(particleXY(15, 1, 16) == 16);  // 1*16 + (15-15)
}

static void test_wrap_delta() {
  float dx, dy;
  particleWrapDelta(0.0f, 0.0f, 15.0f, 0.0f, 16.0f, &dx, &dy);
  // shortest from 0 to 15 on torus of 16 is -1 (left), not +15
  assert(std::fabs(dx - (-1.0f)) < 1e-5f);
  assert(std::fabs(dy - 0.0f) < 1e-5f);
}

static void test_wrap_pos_negative() {
  assert(std::fabs(particleWrapPos(-0.5f, 16.0f) - 15.5f) < 1e-5f);
}

static void test_wrap_pos_overflow() {
  assert(std::fabs(particleWrapPos(16.25f, 16.0f) - 0.25f) < 1e-5f);
}

int main() {
  test_xy_even_row();
  test_xy_odd_row();
  test_wrap_delta();
  test_wrap_pos_negative();
  test_wrap_pos_overflow();
  std::puts("particle_math_test: OK");
  return 0;
}

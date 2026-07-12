#include <cassert>
#include <cmath>
#include <cstdio>
#include "../firmware/particle_life/particle_math.h"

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

static void test_force_attract_toward() {
  float ax = 0, ay = 0;
  // A at (0,0), B at (2,0), affinity +4, r=4, d=2
  // falloff (1 - 2/4) = 0.5; mag = scale * 4 * 0.5 = scale*2
  // unit toward B = (1,0); attract => ax positive
  particleForceAccel(0, 0, 2, 0, 16, /*affinity*/ 4, /*scale*/ 1.0f, &ax, &ay);
  assert(ax > 0.0f);
  assert(std::fabs(ay) < 1e-5f);
  assert(std::fabs(ax - 2.0f) < 1e-4f);
}

static void test_force_repel_away() {
  float ax = 0, ay = 0;
  particleForceAccel(0, 0, 2, 0, 16, /*affinity*/ -4, /*scale*/ 1.0f, &ax, &ay);
  assert(ax < 0.0f);
  assert(std::fabs(ax - (-2.0f)) < 1e-4f);
}

static void test_force_out_of_range_zero() {
  float ax = 0, ay = 0;
  // d=5, |affinity|=4 → no force
  particleForceAccel(0, 0, 5, 0, 16, 4, 1.0f, &ax, &ay);
  assert(std::fabs(ax) < 1e-6f && std::fabs(ay) < 1e-6f);
}

static void test_force_zero_affinity() {
  float ax = 0, ay = 0;
  particleForceAccel(0, 0, 1, 0, 16, 0, 1.0f, &ax, &ay);
  assert(std::fabs(ax) < 1e-6f && std::fabs(ay) < 1e-6f);
}

static void test_clamp_speed() {
  float vx = 3.0f, vy = 4.0f; // speed 5
  particleClampSpeed(&vx, &vy, 1.0f);
  float s = std::sqrt(vx * vx + vy * vy);
  assert(std::fabs(s - 1.0f) < 1e-4f);
}

int main() {
  test_xy_even_row();
  test_xy_odd_row();
  test_wrap_delta();
  test_wrap_pos_negative();
  test_wrap_pos_overflow();
  test_force_attract_toward();
  test_force_repel_away();
  test_force_out_of_range_zero();
  test_force_zero_affinity();
  test_clamp_speed();
  std::puts("particle_math_test: OK");
  return 0;
}

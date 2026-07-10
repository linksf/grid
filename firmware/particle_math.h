#pragma once

#include <cmath>
#include <cstdint>

inline int particleXY(int x, int y, int width) {
  if (y & 1) {
    return y * width + (width - 1 - x);
  }
  return y * width + x;
}

// Shortest signed delta from (x0,y0) to (x1,y1) on a size×size torus.
inline void particleWrapDelta(float x0, float y0, float x1, float y1, float size,
                              float* dx, float* dy) {
  float ddx = x1 - x0;
  float ddy = y1 - y0;
  if (ddx > size * 0.5f) ddx -= size;
  if (ddx < -size * 0.5f) ddx += size;
  if (ddy > size * 0.5f) ddy -= size;
  if (ddy < -size * 0.5f) ddy += size;
  *dx = ddx;
  *dy = ddy;
}

inline float particleWrapPos(float v, float size) {
  v = std::fmod(v, size);
  if (v < 0.0f) v += size;
  return v;
}

inline float particleDist(float dx, float dy) {
  return std::sqrt(dx * dx + dy * dy);
}

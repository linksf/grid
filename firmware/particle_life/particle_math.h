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

// Adds acceleration on particle at (x0,y0) due to particle at (x1,y1).
// affinity: -8..8 (0 = none). scale: FORCE_SCALE.
inline void particleForceAccel(float x0, float y0, float x1, float y1, float size,
                               int8_t affinity, float scale,
                               float* ax, float* ay) {
  *ax = 0.0f;
  *ay = 0.0f;
  if (affinity == 0) return;

  float dx, dy;
  particleWrapDelta(x0, y0, x1, y1, size, &dx, &dy);
  float d = particleDist(dx, dy);
  float r = static_cast<float>(affinity < 0 ? -affinity : affinity);
  if (d > r || d < 1e-6f) return;

  float falloff = 1.0f - (d / r);
  float mag = scale * r * falloff;
  float inv = 1.0f / d;
  float ux = dx * inv;
  float uy = dy * inv;
  if (affinity < 0) {
    ux = -ux;
    uy = -uy;
  }
  *ax = ux * mag;
  *ay = uy * mag;
}

inline void particleClampSpeed(float* vx, float* vy, float maxSpeed) {
  float s2 = (*vx) * (*vx) + (*vy) * (*vy);
  float max2 = maxSpeed * maxSpeed;
  if (s2 > max2 && s2 > 0.0f) {
    float s = std::sqrt(s2);
    float k = maxSpeed / s;
    *vx *= k;
    *vy *= k;
  }
}

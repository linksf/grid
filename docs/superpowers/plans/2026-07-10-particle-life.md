# Particle Life LED Simulation Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Ship a FastLED Particle Life sketch on ESP32-S3 that runs ~56 particles on a 16×16 zigzag WS2812 grid with drifting affinities, species recoloring, wrap edges, and short trails.

**Architecture:** Pure math helpers live in a header-only module (host-testable). The Arduino sketch owns particles, affinity matrix, drift/recolor, integration, and LED rendering. Spec: `docs/superpowers/specs/2026-07-10-particle-life-design.md`.

**Tech Stack:** C++17 (host tests), Arduino/FastLED (ESP32-S3), WS2812B GRB on pin 12.

---

## File structure

| File | Responsibility |
|------|----------------|
| `firmware/particle_math.h` | Header-only: zigzag `XY`, toroidal delta/distance, wrap position, force contribution, speed clamp |
| `tests/particle_math_test.cpp` | Host unit tests for math helpers (no Arduino/FastLED) |
| `firmware/particle_life.ino` | Full sketch: setup, particles, affinity, drift, sim loop, render |
| `firmware/kalidascope.ino` | **Do not modify** |

---

### Task 1: Zigzag XY + wrap helpers (TDD)

**Files:**
- Create: `firmware/particle_math.h`
- Create: `tests/particle_math_test.cpp`

- [ ] **Step 1: Write the failing tests**

Create `tests/particle_math_test.cpp`:

```cpp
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
```

- [ ] **Step 2: Run tests — expect compile failure**

```bash
c++ -std=c++17 -O0 -Wall -Wextra -o /tmp/particle_math_test tests/particle_math_test.cpp
```

Expected: FAIL — `particle_math.h` missing or symbols undefined.

- [ ] **Step 3: Implement math header (XY + wrap only)**

Create `firmware/particle_math.h`:

```cpp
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
```

- [ ] **Step 4: Run tests — expect PASS**

```bash
c++ -std=c++17 -O0 -Wall -Wextra -o /tmp/particle_math_test tests/particle_math_test.cpp && /tmp/particle_math_test
```

Expected: `particle_math_test: OK`

- [ ] **Step 5: Commit** (skip if repo not initialized; otherwise)

```bash
git add firmware/particle_math.h tests/particle_math_test.cpp
git commit -m "$(cat <<'EOF'
Add particle math helpers and host tests for XY/wrap.

EOF
)"
```

---

### Task 2: Force contribution helper (TDD)

**Files:**
- Modify: `firmware/particle_math.h`
- Modify: `tests/particle_math_test.cpp`

- [ ] **Step 1: Add failing force tests**

Append to `tests/particle_math_test.cpp` (and call from `main`):

```cpp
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
```

- [ ] **Step 2: Run tests — expect link/compile failure on new symbols**

```bash
c++ -std=c++17 -O0 -Wall -Wextra -o /tmp/particle_math_test tests/particle_math_test.cpp
```

Expected: FAIL — `particleForceAccel` / `particleClampSpeed` undeclared.

- [ ] **Step 3: Implement force + clamp in header**

Append to `firmware/particle_math.h`:

```cpp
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
```

- [ ] **Step 4: Run tests — expect PASS**

```bash
c++ -std=c++17 -O0 -Wall -Wextra -o /tmp/particle_math_test tests/particle_math_test.cpp && /tmp/particle_math_test
```

Expected: `particle_math_test: OK`

- [ ] **Step 5: Commit**

```bash
git add firmware/particle_math.h tests/particle_math_test.cpp
git commit -m "$(cat <<'EOF'
Add particle force and speed-clamp helpers with tests.

EOF
)"
```

---

### Task 3: Sketch skeleton — hardware + XY render smoke

**Files:**
- Create: `firmware/particle_life.ino`

- [ ] **Step 1: Create sketch with constants, LED buffer, XY, setup/loop smoke test**

Create `firmware/particle_life.ino`:

```cpp
#include <FastLED.h>
#include "particle_math.h"

#define LED_PIN        12
#define COLOR_ORDER    GRB
#define CHIPSET        WS2812B
#define MATRIX_WIDTH   16
#define MATRIX_HEIGHT  16
#define MATRIX_SIZE    16
#define NUM_LEDS       (MATRIX_WIDTH * MATRIX_HEIGHT)
#define BRIGHTNESS     32

CRGB leds[NUM_LEDS];

void setup() {
  FastLED.addLeds<CHIPSET, LED_PIN, COLOR_ORDER>(leds, NUM_LEDS);
  FastLED.setBrightness(BRIGHTNESS);
  FastLED.clear(true);
  FastLED.show();
}

void loop() {
  // Smoke: chase a single white pixel along zigzag order
  static int i = 0;
  fadeToBlackBy(leds, NUM_LEDS, 64);
  leds[i] = CRGB::White;
  FastLED.show();
  i = (i + 1) % NUM_LEDS;
  delay(20);
}
```

- [ ] **Step 2: Build/upload with Arduino IDE or CLI to ESP32-S3**

Verify on hardware: a white pixel snakes through the zigzag (row 0 L→R, row 1 R→L, …). If the path looks wrong, fix `particleXY` / wiring assumptions before continuing.

- [ ] **Step 3: Commit**

```bash
git add firmware/particle_life.ino
git commit -m "$(cat <<'EOF'
Add particle_life sketch skeleton with zigzag smoke chase.

EOF
)"
```

---

### Task 4: Particles, palette, affinity init, force + integrate + render

**Files:**
- Modify: `firmware/particle_life.ino`

- [ ] **Step 1: Replace smoke loop with full simulation (no drift/recolor yet)**

Replace the body of `firmware/particle_life.ino` with:

```cpp
#include <FastLED.h>
#include "particle_math.h"

#define LED_PIN        12
#define COLOR_ORDER    GRB
#define CHIPSET        WS2812B
#define MATRIX_WIDTH   16
#define MATRIX_HEIGHT  16
#define MATRIX_SIZE    16.0f
#define NUM_LEDS       (MATRIX_WIDTH * MATRIX_HEIGHT)

#define NUM_PARTICLES  56
#define MAX_COLORS     6
#define BRIGHTNESS     32
#define FADE_AMOUNT    40
#define FORCE_SCALE    0.08f
#define FRICTION       0.90f
#define MAX_SPEED      1.2f

struct Particle {
  float x, y;
  float vx, vy;
  uint8_t color;
};

CRGB leds[NUM_LEDS];
Particle particles[NUM_PARTICLES];
int8_t affinity[MAX_COLORS][MAX_COLORS];

const CRGB kPalette[MAX_COLORS] = {
  CRGB(255, 60, 60),
  CRGB(60, 160, 255),
  CRGB(60, 220, 120),
  CRGB(255, 200, 40),
  CRGB(180, 80, 255),
  CRGB(255, 120, 40),
};

static uint8_t countActiveSpecies() {
  bool present[MAX_COLORS] = {};
  for (int i = 0; i < NUM_PARTICLES; i++) {
    present[particles[i].color] = true;
  }
  uint8_t n = 0;
  for (int c = 0; c < MAX_COLORS; c++) {
    if (present[c]) n++;
  }
  return n;
}

static void initAffinity() {
  for (int i = 0; i < MAX_COLORS; i++) {
    for (int j = 0; j < MAX_COLORS; j++) {
      affinity[i][j] = (int8_t)random(-8, 9); // -8..8 inclusive
    }
  }
}

static void initParticles() {
  // Start with 4 species
  for (int i = 0; i < NUM_PARTICLES; i++) {
    particles[i].x = random(0, MATRIX_WIDTH) + random8() / 255.0f;
    particles[i].y = random(0, MATRIX_HEIGHT) + random8() / 255.0f;
    particles[i].vx = 0;
    particles[i].vy = 0;
    particles[i].color = i % 4;
  }
}

static void stepForcesAndIntegrate() {
  for (int i = 0; i < NUM_PARTICLES; i++) {
    float ax = 0, ay = 0;
    Particle& a = particles[i];
    for (int j = 0; j < NUM_PARTICLES; j++) {
      if (i == j) continue;
      Particle& b = particles[j];
      float fax = 0, fay = 0;
      particleForceAccel(a.x, a.y, b.x, b.y, MATRIX_SIZE,
                         affinity[a.color][b.color], FORCE_SCALE,
                         &fax, &fay);
      ax += fax;
      ay += fay;
    }
    a.vx = (a.vx + ax) * FRICTION;
    a.vy = (a.vy + ay) * FRICTION;
    particleClampSpeed(&a.vx, &a.vy, MAX_SPEED);
    a.x = particleWrapPos(a.x + a.vx, MATRIX_SIZE);
    a.y = particleWrapPos(a.y + a.vy, MATRIX_SIZE);
  }
}

static void renderParticles() {
  fadeToBlackBy(leds, NUM_LEDS, FADE_AMOUNT);
  for (int i = 0; i < NUM_PARTICLES; i++) {
    int x = (int)particles[i].x;
    int y = (int)particles[i].y;
    if (x < 0) x = 0;
    if (y < 0) y = 0;
    if (x >= MATRIX_WIDTH) x = MATRIX_WIDTH - 1;
    if (y >= MATRIX_HEIGHT) y = MATRIX_HEIGHT - 1;
    leds[particleXY(x, y, MATRIX_WIDTH)] = kPalette[particles[i].color];
  }
  FastLED.show();
}

void setup() {
  delay(200);
  random16_add_entropy(esp_random());
  FastLED.addLeds<CHIPSET, LED_PIN, COLOR_ORDER>(leds, NUM_LEDS);
  FastLED.setBrightness(BRIGHTNESS);
  FastLED.clear(true);
  FastLED.show();
  initAffinity();
  initParticles();
}

void loop() {
  stepForcesAndIntegrate();
  renderParticles();
  // ~40–60 FPS; no delay if show is slow enough — add delay(10) if needed
}
```

Note: `countActiveSpecies` is included for Task 5; unused warning is fine or mark `(void)countActiveSpecies;` until then.

- [ ] **Step 2: Upload and verify on device**

Expected:
- Multiple colored dots with short trails
- Clustering / fleeing behavior (depends on random affinity)
- Particles wrap across edges (no wall pile-up)
- If motion is frozen: raise `FORCE_SCALE` (e.g. 0.15). If chaotic: lower it or raise `FRICTION`.

- [ ] **Step 3: Commit**

```bash
git add firmware/particle_life.ino
git commit -m "$(cat <<'EOF'
Implement core particle life forces, integration, and trails.

EOF
)"
```

---

### Task 5: Affinity drift + species recoloring

**Files:**
- Modify: `firmware/particle_life.ino`

- [ ] **Step 1: Add drift/recolor helpers and call them from `loop`**

Add after the tunables:

```cpp
#define AFFINITY_NUDGE_FRAMES  60    // ~1–2s at ~40–60 FPS
#define RECOLOR_FRAMES         600   // tens of seconds
```

Add helpers (reuse `countActiveSpecies` from Task 4):

```cpp
static void collectActive(bool present[MAX_COLORS], uint8_t* activeIdx, uint8_t* activeCount) {
  for (int c = 0; c < MAX_COLORS; c++) present[c] = false;
  for (int i = 0; i < NUM_PARTICLES; i++) present[particles[i].color] = true;
  *activeCount = 0;
  for (int c = 0; c < MAX_COLORS; c++) {
    if (present[c]) activeIdx[(*activeCount)++] = (uint8_t)c;
  }
}

static void nudgeAffinity() {
  bool present[MAX_COLORS];
  uint8_t activeIdx[MAX_COLORS];
  uint8_t activeCount = 0;
  collectActive(present, activeIdx, &activeCount);
  if (activeCount == 0) return;

  uint8_t i = activeIdx[random(activeCount)];
  uint8_t j = activeIdx[random(activeCount)];
  int8_t delta = random(2) ? (int8_t)1 : (int8_t)-1;
  int16_t next = (int16_t)affinity[i][j] + delta;
  if (next > 8) next = 8;
  if (next < -8) next = -8;
  affinity[i][j] = (int8_t)next;
}

static uint8_t pickUnused(const bool present[MAX_COLORS]) {
  uint8_t unused[MAX_COLORS];
  uint8_t n = 0;
  for (int c = 0; c < MAX_COLORS; c++) {
    if (!present[c]) unused[n++] = (uint8_t)c;
  }
  if (n == 0) return 0;
  return unused[random(n)];
}

static uint8_t pickOtherActive(const uint8_t* activeIdx, uint8_t activeCount, uint8_t notColor) {
  if (activeCount <= 1) return notColor;
  uint8_t choice;
  do {
    choice = activeIdx[random(activeCount)];
  } while (choice == notColor && activeCount > 1);
  return choice;
}

static void recolorOneParticle() {
  bool present[MAX_COLORS];
  uint8_t activeIdx[MAX_COLORS];
  uint8_t activeCount = 0;
  collectActive(present, activeIdx, &activeCount);

  int idx = random(NUM_PARTICLES);
  uint8_t oldColor = particles[idx].color;
  uint8_t newColor = oldColor;

  if (activeCount < 3) {
    newColor = pickUnused(present);
  } else if (activeCount == 6) {
    newColor = pickOtherActive(activeIdx, activeCount, oldColor);
  } else {
    // 3–5 active: 70% shuffle among active, 20% introduce, 10% retire-friendly shuffle
    uint8_t roll = random8();
    if (roll < 178) {
      newColor = pickOtherActive(activeIdx, activeCount, oldColor);
    } else if (roll < 230 && activeCount < 6) {
      newColor = pickUnused(present);
    } else {
      newColor = pickOtherActive(activeIdx, activeCount, oldColor);
    }
  }

  // Keep active count from dropping below 3 when retiring a singleton species.
  if (newColor != oldColor) {
    int members = 0;
    for (int i = 0; i < NUM_PARTICLES; i++) {
      if (particles[i].color == oldColor) members++;
    }
    bool introducing = !present[newColor];
    if (members == 1 && !introducing && activeCount <= 3) {
      newColor = oldColor;
    }
  }

  particles[idx].color = newColor;
}
```
In `loop()`:

```cpp
void loop() {
  static uint16_t frame = 0;
  frame++;

  if (frame % AFFINITY_NUDGE_FRAMES == 0) {
    nudgeAffinity();
  }
  if (frame % RECOLOR_FRAMES == 0) {
    recolorOneParticle();
  }

  stepForcesAndIntegrate();
  renderParticles();
}
```

- [ ] **Step 2: Upload and verify over a few minutes**

Expected:
- Affinity chemistry changes (clusters form/break without reboot)
- Occasional color changes on individual particles
- Species count stays visually in roughly 3–6 colors
- Host tests from Tasks 1–2 still pass:

```bash
c++ -std=c++17 -O0 -Wall -Wextra -o /tmp/particle_math_test tests/particle_math_test.cpp && /tmp/particle_math_test
```

- [ ] **Step 3: Commit**

```bash
git add firmware/particle_life.ino
git commit -m "$(cat <<'EOF'
Add drifting affinities and conserved-population species recoloring.

EOF
)"
```

---

### Task 6: Final polish + verification against success criteria

**Files:**
- Modify: `firmware/particle_life.ino` (tunables only if needed)

- [ ] **Step 1: Dial tunables on device**

Adjust only header constants until success criteria pass:

| Symptom | Adjust |
|---------|--------|
| Too still | ↑ `FORCE_SCALE` or ↓ `FRICTION` |
| Too chaotic / blur | ↓ `FORCE_SCALE` or ↑ `FRICTION` or ↓ `MAX_SPEED` |
| Trails too long | ↑ `FADE_AMOUNT` |
| Trails too short | ↓ `FADE_AMOUNT` |
| Chemistry thrash | ↑ `AFFINITY_NUDGE_FRAMES` |
| Species change too fast | ↑ `RECOLOR_FRAMES` |

Suggested final defaults if untuned: `FORCE_SCALE 0.08`, `FRICTION 0.90`, `MAX_SPEED 1.2`, `FADE_AMOUNT 40`, `AFFINITY_NUDGE_FRAMES 60`, `RECOLOR_FRAMES 600`.

- [ ] **Step 2: Checklist vs spec success criteria**

- [ ] Particles cluster / orbit / flee by color
- [ ] Chemistry + species mix change over minutes
- [ ] Short smooth trails (not teleporting)
- [ ] ≥30 FPS feel on ESP32-S3 with 56 particles
- [ ] Wrap edges — continuous flow, no wall piles
- [ ] `kalidascope.ino` untouched
- [ ] Host math tests still OK

- [ ] **Step 3: Commit final tunables**

```bash
git add firmware/particle_life.ino
git commit -m "$(cat <<'EOF'
Tune particle life defaults for stable emergent motion on 16x16.

EOF
)"
```

---

## Spec coverage (self-review)

| Spec requirement | Task |
|------------------|------|
| Continuous Particle Life physics | 4 |
| Affinity −8…8 = radius + strength | 2, 4 |
| Toroidal wrap | 1, 4 |
| Short trails | 4 |
| Medium density 56 | 4 |
| Affinity slow drift | 5 |
| Species 3–6 via recolor, population conserved | 5 |
| New `particle_life.ino`, keep kaleidoscope | 3–5 |
| Pin 12 / WS2812B / zigzag / brightness ~32 | 3–4 |
| Tunables at top | 4–6 |
| Host-testable math | 1–2 |

**Placeholder scan:** none intentional.  
**Type consistency:** `particleXY`, `particleWrapDelta`, `particleWrapPos`, `particleForceAccel`, `particleClampSpeed`, `Particle`, `affinity[][]`, `kPalette` used consistently across tasks.

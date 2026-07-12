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
#define AFFINITY_NUDGE_FRAMES  60    // ~1–2s at ~40–60 FPS
#define RECOLOR_FRAMES         600   // tens of seconds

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

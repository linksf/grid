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
  (void)countActiveSpecies;
}

void loop() {
  stepForcesAndIntegrate();
  renderParticles();
  // ~40–60 FPS; no delay if show is slow enough — add delay(10) if needed
}

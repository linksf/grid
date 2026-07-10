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

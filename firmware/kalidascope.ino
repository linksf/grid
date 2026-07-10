// LEDMatrix - Version: Latest
#include <LEDMatrix.h>

// LEDSprites - Version: Latest
#include <LEDSprites.h>

#include <FastLED.h>


// Change the next 6 defines to match your matrix type and size

#define LED_PIN        12
#define COLOR_ORDER    GRB
#define CHIPSET        WS2812B
int gHue = random8();
#define MATRIX_WIDTH   16
#define MATRIX_HEIGHT  16
#define MATRIX_TYPE    HORIZONTAL_ZIGZAG_MATRIX
const int NUM_LEDS = MATRIX_WIDTH * MATRIX_HEIGHT;
cLEDMatrix<MATRIX_WIDTH, MATRIX_HEIGHT, MATRIX_TYPE> leds;
CRGBPalette16 palettes[] = {ForestColors_p, OceanColors_p, LavaColors_p, CloudColors_p, HeatColors_p, PartyColors_p};
int thisFade = 32;
int sqrWidth;
int sqrHeight;
const uint8_t SquareData[] =
{
  B8_2BIT(11111110),
  B8_2BIT(11111110),
  B8_2BIT(11111110),
  B8_2BIT(11111110),
  B8_2BIT(11111110),
  B8_2BIT(11111110),
  B8_2BIT(11111110),
  // frame2
  B8_2BIT(11111110),
  B8_2BIT(11111110),
  B8_2BIT(11111110),
  B8_2BIT(11111110),
  B8_2BIT(11111110),
  B8_2BIT(11111110),
  B8_2BIT(11111110)
};
const uint8_t SquareMask[] =
{
  B8_2BIT(11111110),
  B8_2BIT(11111110),
  B8_2BIT(11111110),
  B8_2BIT(11111110),
  B8_2BIT(11111110),
  B8_2BIT(11111110),
  B8_2BIT(11111110)
};
cLEDSprites Sprites(&leds);

int MAX_SQUARES = 16;
int NUM_COLS =;
cSprite Shape[MAX_SQUARES];
struct CRGB ColTabs[MAX_SQUARES][NUM_COLS];
int NumSquares;




CRGBPalette16 currentPalette = palettes[0];
CRGBPalette16 targetPalette = palettes[1];
void addSprites() {
  MAX_SQUARES = random(1, 12);
  NUM_COLS = random(8, 32);
  Sprites.RemoveAllSprites();
  sqrWidth = random(1, 2);
  sqrHeight = random(1, 2);
  int16_t x = MATRIX_WIDTH - sqrWidth - 1;
  int y = 0;
  int8_t xc = -1, yc = 1;
  NumSquares = 0;
  while ((NumSquares < MAX_SQUARES) && (x < (MATRIX_WIDTH - sqrWidth)))
  {
    for (int i = 0; i < NUM_COLS; i++)
      ColTabs[NumSquares][i] = ColorFromPalette( currentPalette, random8(), 128);
    Shape[NumSquares].Setup(sqrWidth, sqrHeight, SquareData, 1, _2BIT, ColTabs[NumSquares], SquareMask);
    //0/*X*/, 0/*Y*/, 0/*Frame*/, 0/*FrameRate*/, +1/*XChange*/, 1/*XRate*/, +1/*YChange*/, 1/*YRate*/, SPRITE_DETECT_EDGE | SPRITE_X_KEEPIN | SPRITE_Y_KEEPIN
    Shape[NumSquares].SetPositionFrameMotionOptions(x, y, 0, 0, 1, random(1, 8), 1, random(1, 4), SPRITE_DETECT_EDGE | SPRITE_X_KEEPIN | SPRITE_Y_KEEPIN);
    Sprites.AddSprite(&Shape[NumSquares]);
    ++NumSquares;
    x += (((sqrWidth * 5) / 3) * xc);
    if (x <= 0)
    {
      x = abs(x);
      xc = +1;
    }
    y += yc;
    if ( (y == 0) || (y == (MATRIX_HEIGHT - sqrHeight)) )
      yc = 0 - yc;
  }
}
void updateSprites() {
  Sprites.UpdateSprites();
  for (int i = 0; i < NumSquares; i++)
  {
    if (Shape[i].GetFlags() & SPRITE_EDGE_X_MAX)
      Sprites.ChangePriority(&Shape[i], SPR_BACK);
    else if (Shape[i].GetFlags() & SPRITE_EDGE_X_MIN | SPRITE_EDGE_Y_MIN)
      Sprites.ChangePriority(&Shape[i], SPR_FRONT);
  }
  Sprites.RenderSprites();
}
void fadeEm(int value) {
  for (int i = 0; i < NUM_LEDS; i++) {
    leds(i).fadeToBlackBy(value);
  }

}
void reflect(int count) {
  switch (count) {
    case 0:    // your hand is on the sensor
      leds.QuadrantMirror();
      break;
    case 1:    // your hand is close to the sensor
      leds.QuadrantMirror();
      break;
    case 2:    // your hand is a few inches from the sensor
      leds.QuadrantMirror();
      break;
    case 3:    // your hand is nowhere near the sensor
      leds.QuadrantRotateMirror();
      break;
    case 4:    // your hand is on the sensor
      leds.TriangleTopMirror();
      break;
    case 5:    // your hand is close to the sensor
      leds.TriangleBottomMirror();
      break;
    case 6:    // your hand is a few inches from the sensor
      leds.QuadrantTopTriangleMirror();
      break;
    case 7:    // your hand is nowhere near the sensor
      leds.QuadrantBottomTriangleMirror();
      break;
    default:
      break;
  }
}
void setup()
{
  FastLED.addLeds<CHIPSET, LED_PIN, COLOR_ORDER>(leds[0], leds.Size());
  FastLED.setBrightness(32);
  FastLED.clear(true);
  delay(500);
  FastLED.show();
  addSprites();
}
void loop()
{
  //    leds.clear();
  static int thisFade = 32;
  updateSprites();
  fadeEm(thisFade);
  reflect((millis() / 20000) % 8);
  FastLED.show();
  FastLED.delay(10);
  EVERY_N_SECONDS(30) {
    SetupRandomPalette();
  }
  EVERY_N_SECONDS(5) {
    addSprites();
  }
  EVERY_N_MILLISECONDS(800) {
    uint8_t maxChanges = 24;
    nblendPaletteTowardPalette(currentPalette, targetPalette, maxChanges);
  }

}
void SetupRandomPalette()
{
  gHue = random8 ();
  targetPalette = palettes[random(6)];

}
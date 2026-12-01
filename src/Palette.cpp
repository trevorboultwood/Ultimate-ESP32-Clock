#include "Palette.h"

static const CRGBPalette16 palettes[] = {
    HeatColors_p,
    LavaColors_p,
    RainbowColors_p,
    RainbowStripeColors_p,
    CloudColors_p,
};
static const int paletteCount = sizeof(palettes) / sizeof(palettes[0]);

CRGBPalette16 currentPalette = palettes[0];

CRGB ColorFromCurrentPalette(uint8_t index, uint8_t brightness, TBlendType blendType)
{
  return ColorFromPalette(currentPalette, index, brightness, blendType);
}

void pickRandomPalette()
{
  currentPalette = palettes[random(0, paletteCount)];
}

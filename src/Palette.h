#pragma once
// The one colour palette every pattern draws from.
// (Previously main.cpp and Effects each had their own, and the Effects one
// was never filled in - so some patterns drew in black.)

#include <FastLED.h>

extern CRGBPalette16 currentPalette;

CRGB ColorFromCurrentPalette(uint8_t index = 0, uint8_t brightness = 255, TBlendType blendType = LINEARBLEND);

// Switch to a random palette from the built-in list.
void pickRandomPalette();

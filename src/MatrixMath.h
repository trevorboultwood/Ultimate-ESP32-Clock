#pragma once
// Small helpers for working with the LED buffer.

#include <FastLED.h>

// Convert an (x, y) position to an index in Effects::leds.
// Off-panel positions return 0, a spare slot that is never displayed, so
// effects can safely "draw" off the edge.
// (FastLED declares this exact signature and expects the sketch to define it.)
uint16_t XY(uint8_t x, uint8_t y);

// Like FastLED's beatsin8, but with a cosine wave.
inline uint8_t beatcos8(accum88 beats_per_minute, uint8_t lowest = 0, uint8_t highest = 255,
                        uint32_t timebase = 0, uint8_t phase_offset = 0)
{
  uint8_t beat = beat8(beats_per_minute, timebase);
  uint8_t beatcos = cos8(beat + phase_offset);
  return lowest + scale8(beatcos, highest - lowest);
}

// sin8(theta) scaled into the range [lowest, highest].
inline uint8_t mapsin8(uint8_t theta, uint8_t lowest = 0, uint8_t highest = 255)
{
  return lowest + scale8(sin8(theta), highest - lowest);
}

// cos8(theta) scaled into the range [lowest, highest].
inline uint8_t mapcos8(uint8_t theta, uint8_t lowest = 0, uint8_t highest = 255)
{
  return lowest + scale8(cos8(theta), highest - lowest);
}

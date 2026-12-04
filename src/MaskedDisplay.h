#pragma once
// A drawing surface that passes every pixel straight through to the real
// display, but also records lit pixels in a ClockMask.
//
// The Tetris library is handed this instead of the display, so we learn
// exactly where the digits are without having to modify the library.

#include <Adafruit_GFX.h>
#include "ClockMask.h"

class MaskedDisplay : public Adafruit_GFX
{
public:
  MaskedDisplay(Adafruit_GFX &target, ClockMask &mask);

  // Every Adafruit_GFX shape (rects, lines, text) ends up calling this.
  void drawPixel(int16_t x, int16_t y, uint16_t color) override;

  // Where pixels go: the real panel, or an off-screen frame being built.
  void setTarget(Adafruit_GFX &target) { target_ = &target; }

private:
  Adafruit_GFX *target_;
  ClockMask &mask_;
};

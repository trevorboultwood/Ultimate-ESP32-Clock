#pragma once
// Remembers which pixels currently belong to the clock digits, so the
// background patterns can draw around them instead of over them.
// (This replaces the old currentDisplay class.)

#include "Config.h"

class Adafruit_GFX;

class ClockMask
{
public:
  void add(int x, int y);
  void remove(int x, int y);
  void clear();

  // True if (x, y) is part of the clock. Anything off-panel returns false.
  bool contains(int x, int y) const;

  // Redraw the clock pixels as white outlines with black centres, so a busy
  // background shows through them.
  void drawOutline(Adafruit_GFX &target) const;

private:
  static bool inBounds(int x, int y)
  {
    return x >= 0 && x < MATRIX_WIDTH && y >= 0 && y < MATRIX_HEIGHT;
  }

  bool pixels_[MATRIX_WIDTH][MATRIX_HEIGHT] = {};
};

extern ClockMask clockMask;

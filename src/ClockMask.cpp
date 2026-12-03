#include "ClockMask.h"
#include <string.h>

ClockMask clockMask;

void ClockMask::add(int x, int y)
{
  if (inBounds(x, y))
    pixels_[x][y] = true;
}

void ClockMask::remove(int x, int y)
{
  if (inBounds(x, y))
    pixels_[x][y] = false;
}

void ClockMask::clear()
{
  memset(pixels_, 0, sizeof(pixels_));
}

bool ClockMask::contains(int x, int y) const
{
  return inBounds(x, y) && pixels_[x][y];
}

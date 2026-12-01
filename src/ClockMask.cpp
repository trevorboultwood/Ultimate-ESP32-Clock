#include "ClockMask.h"
#include <Adafruit_GFX.h>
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

void ClockMask::drawOutline(Adafruit_GFX &target) const
{
  for (int x = 0; x < MATRIX_WIDTH; x++)
  {
    for (int y = 0; y < MATRIX_HEIGHT; y++)
    {
      if (!contains(x, y))
        continue;

      // A clock pixel is on the edge if any of its 8 neighbours isn't.
      bool edge = false;
      for (int dx = -1; dx <= 1 && !edge; dx++)
        for (int dy = -1; dy <= 1 && !edge; dy++)
          if (!contains(x + dx, y + dy))
            edge = true;

      target.drawPixel(x, y, edge ? 0xFFFF : 0x0000); // white : black
    }
  }
}

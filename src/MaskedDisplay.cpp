#include "MaskedDisplay.h"
#include "Config.h"

MaskedDisplay::MaskedDisplay(Adafruit_GFX &target, ClockMask &mask)
    : Adafruit_GFX(MATRIX_WIDTH, MATRIX_HEIGHT), target_(&target), mask_(mask)
{
}

void MaskedDisplay::drawPixel(int16_t x, int16_t y, uint16_t color)
{
  target_->drawPixel(x, y, color);

  // Black pixels are "erase" (e.g. the colon blinking off), so they free
  // the spot up for the background again.
  if (color != 0)
    mask_.add(x, y);
  else
    mask_.remove(x, y);
}

#include "Patterns.h"
#include "Effects.h"
#include "Palette.h"

void SpiroPattern::draw()
{
  effects.DimAll(254);
  effects.ShowFrame();

  bool change = false;

  for (int i = 0; i < spiroCount_; i++)
  {
    uint8_t x = mapsin8(theta1_ + i * spiroOffset_, minX, maxX);
    uint8_t y = mapcos8(theta1_ + i * spiroOffset_, minY, maxY);

    uint8_t x2 = mapsin8(theta2_ + i * spiroOffset_, x - radiusX, x + radiusX);
    uint8_t y2 = mapcos8(theta2_ + i * spiroOffset_, y - radiusY, y + radiusY);

    effects.leds[XY(x2, y2)] = ColorFromCurrentPalette(hueOffset_ + i * spiroOffset_);

    if ((x2 == MATRIX_CENTER_X && y2 == MATRIX_CENTER_Y) ||
        (x2 == MATRIX_CENTRE_X && y2 == MATRIX_CENTRE_Y))
      change = true;
  }

  theta2_ += 1;

  EVERY_N_MILLIS(25)
  {
    theta1_ += 1;
  }

  // Each time the arms meet in the middle, double (or halve) their number.
  EVERY_N_MILLIS(100)
  {
    if (change && !handledChange_)
    {
      handledChange_ = true;

      if (spiroCount_ >= MATRIX_WIDTH || spiroCount_ == 1)
        spiroIncrement_ = !spiroIncrement_;

      if (spiroIncrement_)
      {
        if (spiroCount_ >= 4)
          spiroCount_ *= 2;
        else
          spiroCount_ += 1;
      }
      else
      {
        if (spiroCount_ > 4)
          spiroCount_ /= 2;
        else
          spiroCount_ -= 1;
      }

      spiroOffset_ = 256 / spiroCount_;
    }

    if (!change)
      handledChange_ = false;
  }

  EVERY_N_MILLIS(33)
  {
    hueOffset_ += 1;
  }
}

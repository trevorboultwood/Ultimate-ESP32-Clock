#include "Patterns.h"
#include "Effects.h"
#include "Palette.h"

void DriftPattern::draw()
{
  uint8_t dim = beatsin8(2, 230, 250);
  effects.DimAll(dim);
  effects.ShowFrame();

  for (int i = 2; i <= MATRIX_WIDTH / 2; i++)
  {
    CRGB color = ColorFromCurrentPalette((i - 2) * (240 / (MATRIX_WIDTH / 2)));

    uint8_t x = beatcos8((17 - i) * 2, MATRIX_CENTER_X - i, MATRIX_CENTER_X + i);
    uint8_t y = beatsin8((17 - i) * 2, MATRIX_CENTER_Y - i, MATRIX_CENTER_Y + i);

    effects.savePixel(x, y, color);
  }
}

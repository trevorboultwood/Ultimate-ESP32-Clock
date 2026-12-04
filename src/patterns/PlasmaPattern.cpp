#include "Patterns.h"
#include "Effects.h"
#include "Palette.h"

void PlasmaPattern::draw()
{
  uint8_t wibble = sin8(time_);

  for (int x = 0; x < MATRIX_WIDTH; x++)
  {
    for (int y = 0; y < MATRIX_HEIGHT; y++)
    {
      int16_t v = 0;
      v += sin16(x * wibble * 3 + time_);
      v += cos16(y * (128 - wibble) + time_);
      v += sin16(y * x * cos8(-time_) / 8);
      effects.savePixel(x, y, ColorFromCurrentPalette((v >> 8) + 127));
    }
  }
  effects.ShowFrame();

  time_++;
}

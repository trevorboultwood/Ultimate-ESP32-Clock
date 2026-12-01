#include "Patterns.h"
#include "Effects.h"
#include "Palette.h"

void PlasmaCaleidoscopePattern::draw()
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
      // Written straight to the buffer, clock pixels included: savePixel()
      // would leave digit-shaped holes that the kaleidoscope then mirrors
      // around the screen. ShowFrame() still keeps the digits themselves.
      effects.leds[XY(x, y)] = ColorFromCurrentPalette((v >> 8) + 127);
    }
  }

  effects.Caleidoscope3();
  effects.Caleidoscope1();
  effects.ShowFrame();

  time_++;
}

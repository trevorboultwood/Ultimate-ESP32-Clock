#include "Patterns.h"
#include "Effects.h"
#include "Palette.h"

void RadarPattern::draw()
{
  effects.DimAll(245);
  effects.ShowFrame();

  for (int offset = 0; offset < MATRIX_CENTER_X; offset++)
  {
    byte hue = 255 - (offset * 16 + hueOffset_);
    CRGB color = ColorFromCurrentPalette(hue);
    uint8_t x = mapcos8(theta_, offset, (MATRIX_WIDTH - 1) - offset);
    uint8_t y = mapsin8(theta_, offset, (MATRIX_HEIGHT - 1) - offset);
    effects.leds[XY(x, y)] = color;

    EVERY_N_MILLIS(25)
    {
      theta_ += 2;
      hueOffset_ += 1;
    }
  }
}

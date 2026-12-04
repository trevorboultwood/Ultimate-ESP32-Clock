#include "Patterns.h"
#include "Effects.h"
#include "Palette.h"

void InfinityPattern::draw()
{
  effects.DimAll(250);
  effects.ShowFrame();
  effects.MoveOscillators();

  int x = (MATRIX_WIDTH - 1) - effects.p[1];
  int y = map8(sin8(effects.osci[3]), 8, 23);
  byte hue = sin8(effects.osci[5]);

  // Look the hue up in the palette. (Passing the raw byte as a colour made
  // it a shade of blue.)
  effects.savePixel(x, y, ColorFromCurrentPalette(hue));
}

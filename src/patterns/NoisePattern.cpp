#include "Patterns.h"
#include "Effects.h"
#include "Palette.h"

// Palette repeats this many times across the noise range...
static constexpr uint8_t COLOR_REPEAT = 2;
// ...starting this far into it.
static constexpr uint8_t COLOR_SHIFT = 1;

void NoisePattern::start()
{
  effects.NoiseVariablesSetup();

  // Random drift direction/speed through the noise field.
  dx_ = random8();
  dy_ = random8();
  dz_ = random8();
}

void NoisePattern::draw()
{
  effects.noise_x += dx_;
  effects.noise_y += dy_;
  effects.noise_z += dz_;
  effects.FillNoise();

  for (uint8_t i = 0; i < MATRIX_WIDTH; i++)
  {
    for (uint8_t j = 0; j < MATRIX_HEIGHT; j++)
    {
      uint8_t index = COLOR_REPEAT * (effects.noise[i][j] + COLOR_SHIFT);
      effects.savePixel(i, j, ColorFromCurrentPalette(index));
    }
  }

  effects.ShowFrame();
}

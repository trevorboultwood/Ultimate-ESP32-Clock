#include "Patterns.h"
#include "Effects.h"
#include "Palette.h"

void CaleidoscopePattern::start()
{
  effects.NoiseVariablesSetup();

  // Random drift direction/speed through the noise field.
  dx_ = random8();
  dy_ = random8();
  dz_ = random8();
}

void CaleidoscopePattern::draw()
{
  effects.noise_x += dx_;
  effects.noise_y += dy_;
  effects.noise_z += dz_;
  effects.FillNoise();

  // Colour each pixel from its noise value.
  for (uint8_t i = 0; i < MATRIX_WIDTH; i++)
  {
    for (uint8_t j = 0; j < MATRIX_HEIGHT; j++)
      effects.leds[XY(i, j)] = ColorFromCurrentPalette(effects.noise[i][j]);
  }

  effects.Caleidoscope3();
  effects.Caleidoscope1();

  effects.ShowFrame();
}

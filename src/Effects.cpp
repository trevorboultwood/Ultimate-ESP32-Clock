#include "Effects.h"
#include "ClockMask.h"
#include "Display.h"
#include "Palette.h"

Effects effects;

// ============================================================================
//  Buffer <-> panel
// ============================================================================

static bool touchesDigit(int x, int y)
{
  for (int dy = -1; dy <= 1; dy++)
    for (int dx = -1; dx <= 1; dx++)
      if (clockMask.contains(x + dx, y + dy))
        return true;
  return false;
}

void Effects::ShowFrame()
{
  // How far through the current transition, 0-255.
  uint8_t amount = 255;
  if (fade_ != Fade::None && fadeFrames_)
    amount = fadeStep_ >= fadeFrames_ ? 255 : fadeStep_ * 255 / fadeFrames_;

  for (int y = 0; y < MATRIX_HEIGHT; y++)
  {
    for (int x = 0; x < MATRIX_WIDTH; x++)
    {
      if (clockMask.contains(x, y))
        continue;
      // The dark ring round the digits is drawn here, in the same pass, so
      // each pixel is written once per frame. (Painting it black afterwards
      // let the panel refresh catch the pattern colour first: flicker.)
      if (halo_ && touchesDigit(x, y))
      {
        display.drawPixelRGB888(x, y, 0, 0, 0);
        continue;
      }
      uint16_t i = XY(x, y);
      CRGB c = leds[i];
      switch (fade_)
      {
      case Fade::None:
        break;
      case Fade::In:
        c.nscale8(amount);
        break;
      case Fade::Out:
        c.nscale8(255 - amount);
        break;
      case Fade::Cross:
        c = blend(from_[i], c, amount);
        break;
      }
      display.drawPixelRGB888(x, y, c.r, c.g, c.b);
    }
  }

  // Step the transition on. A fade out stays black until something else
  // (a fade in or crossfade) replaces it.
  if (fade_ != Fade::None && fadeStep_ < fadeFrames_)
    fadeStep_++;
  else if (fade_ == Fade::In || fade_ == Fade::Cross)
    fade_ = Fade::None;
}

// ---- Transitions ------------------------------------------------------------

void Effects::crossfadeFromCurrent(uint16_t frames)
{
  if (!from_)
    from_ = (CRGB *)malloc(sizeof(leds));
  if (!from_)
    return; // out of memory: just cut
  memcpy(from_, leds, sizeof(leds));
  startFade(Fade::Cross, frames);
}

void Effects::fadeIn(uint16_t frames)
{
  startFade(Fade::In, frames);
}

void Effects::fadeOut(uint16_t frames)
{
  startFade(Fade::Out, frames);
}

void Effects::startFade(Fade fade, uint16_t frames)
{
  fade_ = fade;
  fadeFrames_ = frames;
  fadeStep_ = 0;
}

void Effects::ShowFrameComplete()
{
  for (int y = 0; y < MATRIX_HEIGHT; y++)
  {
    for (int x = 0; x < MATRIX_WIDTH; x++)
    {
      const CRGB &led = leds[XY(x, y)];
      display.drawPixelRGB888(x, y, led.r, led.g, led.b);
    }
  }
}

void Effects::ClearFrame()
{
  memset(leds, 0x00, sizeof(leds));
}

void Effects::DimAll(byte value)
{
  for (int i = 0; i < NUM_LEDS; i++)
    leds[i].nscale8(value);
}

void Effects::savePixel(int16_t x, int16_t y, CRGB color)
{
  if (x < 0 || x >= MATRIX_WIDTH || y < 0 || y >= MATRIX_HEIGHT)
    return;

  if (!clockMask.contains(x, y))
    leds[XY(x, y)] = color;
}

// ============================================================================
//  Lines
// ============================================================================

void Effects::BresenhamLine(int x0, int y0, int x1, int y1, byte colorIndex)
{
  BresenhamLine(x0, y0, x1, y1, ColorFromCurrentPalette(colorIndex));
}

void Effects::BresenhamLine(int x0, int y0, int x1, int y1, CRGB color)
{
  int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
  int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
  int err = dx + dy, e2;
  for (;;)
  {
    savePixel(x0, y0, color);
    if (x0 == x1 && y0 == y1)
      break;
    e2 = 2 * err;
    if (e2 > dy)
    {
      err += dy;
      x0 += sx;
    }
    if (e2 < dx)
    {
      err += dx;
      y0 += sy;
    }
  }
}

// ============================================================================
//  Oscillators
// ============================================================================

void Effects::MoveOscillators()
{
  osci[0] = osci[0] + 5;
  osci[1] = osci[1] + 2;
  osci[2] = osci[2] + 3;
  osci[3] = osci[3] + 4;
  osci[4] = osci[4] + 1;
  if (osci[4] % 2 == 0)
    osci[5] = osci[5] + 1; // .5
  for (int i = 0; i < 4; i++)
    p[i] = map8(sin8(osci[i]), 0, MATRIX_WIDTH - 1);
}

// ============================================================================
//  Kaleidoscopes
// ============================================================================

void Effects::Caleidoscope1()
{
  for (int x = 0; x < MATRIX_CENTER_X; x++)
  {
    for (int y = 0; y < MATRIX_CENTER_Y; y++)
    {
      leds[XY(MATRIX_WIDTH - 1 - x, y)] = leds[XY(x, y)];
      leds[XY(MATRIX_WIDTH - 1 - x, MATRIX_HEIGHT - 1 - y)] = leds[XY(x, y)];
      leds[XY(x, MATRIX_HEIGHT - 1 - y)] = leds[XY(x, y)];
    }
  }
}

void Effects::Caleidoscope3()
{
  for (int x = 0; x <= MATRIX_CENTRE_X; x++)
  {
    for (int y = 0; y <= x; y++)
      leds[XY(x, y)] = leds[XY(y, x)];
  }
}

// ============================================================================
//  Movement / trails
// ============================================================================

// Square twister, counter-clockwise. x, y = centre, r = radius.
void Effects::SpiralStream(int x, int y, int r, byte dimm)
{
  for (int d = r; d >= 0; d--) // from the outside to the inside
  {
    for (int i = x - d; i <= x + d; i++)
    {
      leds[XY(i, y - d)] += leds[XY(i + 1, y - d)]; // lowest row to the right
      leds[XY(i, y - d)].nscale8(dimm);
    }
    for (int i = y - d; i <= y + d; i++)
    {
      leds[XY(x + d, i)] += leds[XY(x + d, i + 1)]; // right column up
      leds[XY(x + d, i)].nscale8(dimm);
    }
    for (int i = x + d; i >= x - d; i--)
    {
      leds[XY(i, y + d)] += leds[XY(i - 1, y + d)]; // upper row to the left
      leds[XY(i, y + d)].nscale8(dimm);
    }
    for (int i = y + d; i >= y - d; i--)
    {
      leds[XY(x - d, i)] += leds[XY(x - d, i - 1)]; // left column down
      leds[XY(x - d, i)].nscale8(dimm);
    }
  }
}

// ============================================================================
//  Noise
// ============================================================================

void Effects::NoiseVariablesSetup()
{
  noisesmoothing = 200;

  noise_x = random16();
  noise_y = random16();
  noise_z = random16();
  noise_scale_x = 6000;
  noise_scale_y = 6000;
}

void Effects::FillNoise()
{
  for (uint8_t i = 0; i < MATRIX_WIDTH; i++)
  {
    uint32_t ioffset = noise_scale_x * (i - MATRIX_CENTRE_Y);

    for (uint8_t j = 0; j < MATRIX_HEIGHT; j++)
    {
      uint32_t joffset = noise_scale_y * (j - MATRIX_CENTRE_Y);

      byte data = inoise16(noise_x + ioffset, noise_y + joffset, noise_z) >> 8;

      uint8_t olddata = noise[i][j];
      noise[i][j] = scale8(olddata, noisesmoothing) + scale8(data, 256 - noisesmoothing);
    }
  }
}

#include "PxMatrix.h"
#include <algorithm>

PxMATRIX::PxMATRIX(uint16_t width, uint16_t height)
    : Adafruit_GFX(width, height), pixels_(width * height, 0)
{
}

void PxMATRIX::drawPixel(int16_t x, int16_t y, uint16_t color)
{
  // Expand 5/6/5 bits to 8/8/8.
  uint8_t r = (color >> 11) & 0x1F;
  uint8_t g = (color >> 5) & 0x3F;
  uint8_t b = color & 0x1F;
  drawPixelRGB888(x, y, (r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2));
}

void PxMATRIX::drawPixelRGB888(int16_t x, int16_t y, uint8_t r, uint8_t g, uint8_t b)
{
  if (x < 0 || y < 0 || x >= WIDTH || y >= HEIGHT)
    return;
  pixels_[y * WIDTH + x] = ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
}

void PxMATRIX::clearDisplay()
{
  std::fill(pixels_.begin(), pixels_.end(), 0);
}

void PxMATRIX::fillScreen(uint16_t color)
{
  for (int16_t y = 0; y < HEIGHT; y++)
    for (int16_t x = 0; x < WIDTH; x++)
      drawPixel(x, y, color);
}

uint32_t PxMATRIX::pixelRGB(int16_t x, int16_t y) const
{
  return pixels_[y * WIDTH + x];
}

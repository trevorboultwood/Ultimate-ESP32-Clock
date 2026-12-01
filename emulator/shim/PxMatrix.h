#pragma once
// Stand-in for the PxMatrix LED panel driver. Same drawing API as the real
// one (it is an Adafruit_GFX), but the pixels go into a framebuffer that
// the emulator shows in a window.

#include <Adafruit_GFX.h>
#include <vector>

class PxMATRIX : public Adafruit_GFX
{
public:
  PxMATRIX(uint16_t width, uint16_t height);

  // RGB565, like every other Adafruit_GFX display.
  void drawPixel(int16_t x, int16_t y, uint16_t color) override;
  void drawPixelRGB888(int16_t x, int16_t y, uint8_t r, uint8_t g, uint8_t b);

  void clearDisplay();
  void fillScreen(uint16_t color) override;

  // Only matters with double buffering on the real panel; nothing to do here.
  void showBuffer() {}

  // For the emulator window: 0xRRGGBB of one pixel.
  uint32_t pixelRGB(int16_t x, int16_t y) const;

private:
  std::vector<uint32_t> pixels_;
};

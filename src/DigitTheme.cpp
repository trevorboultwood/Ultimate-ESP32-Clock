#include "DigitTheme.h"
#include "ClockMask.h"
#include "Config.h"
#include "Display.h"
#include "Palette.h"

DigitPainter digitPainter;

const char *DigitPainter::name(DigitTheme theme)
{
  switch (theme)
  {
  case DigitTheme::Classic: return "Classic";
  case DigitTheme::White: return "White";
  case DigitTheme::Colour: return "Colour";
  case DigitTheme::Palette: return "Palette";
  case DigitTheme::Rainbow: return "Rainbow";
  case DigitTheme::Sunset: return "Sunset";
  case DigitTheme::Fire: return "Fire";
  case DigitTheme::Ice: return "Ice";
  case DigitTheme::Shuffle: return "Shuffle";
  default: return "?";
  }
}

void DigitPainter::setTheme(DigitTheme theme)
{
  theme_ = theme < DigitTheme::Count ? theme : DigitTheme::Classic;
  if (theme_ == DigitTheme::Shuffle)
    newMinute();
}

void DigitPainter::newMinute()
{
  if (theme_ != DigitTheme::Shuffle)
    return;
  // Any theme but Shuffle itself, and not the same one twice running.
  DigitTheme next;
  do
    next = (DigitTheme)random((int)DigitTheme::Shuffle);
  while (next == shuffled_);
  shuffled_ = next;
}

CRGB DigitPainter::colourAt(int x, int y, CRGB original) const
{
  uint32_t t = millis();
  switch (active())
  {
  case DigitTheme::White:
    return CRGB(255, 255, 255);

  case DigitTheme::Colour:
    return colour_;

  case DigitTheme::Palette:
    // Slowly flowing across the digits.
    return ColorFromCurrentPalette(x * 4 + y * 2 + t / 40);

  case DigitTheme::Rainbow:
    return CHSV(x * 5 - y * 2 + t / 12, 240, 255);

  case DigitTheme::Sunset:
  {
    // The digits sit roughly between rows 22 and 50.
    uint8_t mix = constrain((y - 22) * 255 / 28, 0, 255);
    return blend(CRGB(255, 200, 30), CRGB(230, 30, 130), mix);
  }

  case DigitTheme::Fire:
  {
    // Flames rising up through the digits.
    uint8_t heat = inoise8(x * 40, y * 40 + t / 3, t / 8);
    return ColorFromPalette(HeatColors_p, qadd8(heat, 60));
  }

  case DigitTheme::Ice:
  {
    uint8_t shimmer = inoise8(x * 30 + t / 10, y * 30, t / 20);
    return blend(CRGB(40, 120, 255), CRGB(230, 250, 255), shimmer);
  }

  case DigitTheme::Classic:
  default:
    return original;
  }
}

void DigitPainter::paint(bool halo) const
{
  bool recolour = active() != DigitTheme::Classic;
  if (!recolour && !halo)
    return;

  for (int y = 0; y < MATRIX_HEIGHT; y++)
    for (int x = 0; x < MATRIX_WIDTH; x++)
    {
      if (clockMask.contains(x, y))
      {
        if (recolour)
        {
          CRGB c = colourAt(x, y, CRGB::White);
          display.drawPixelRGB888(x, y, c.r, c.g, c.b);
        }
      }
      else if (halo)
      {
        // A pixel touching a digit: keep it dark.
        bool touches = false;
        for (int dy = -1; dy <= 1 && !touches; dy++)
          for (int dx = -1; dx <= 1 && !touches; dx++)
            touches = clockMask.contains(x + dx, y + dy);
        if (touches)
          display.drawPixelRGB888(x, y, 0, 0, 0);
      }
    }
}

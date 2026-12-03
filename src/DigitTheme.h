#pragma once
// How the clock digits are coloured. The Tetris library draws them in its
// classic block colours; every other theme recolours each digit pixel - as
// the blocks fall, as the sand pours, and every frame once they've landed
// (so animated themes keep moving).
//
// Busy patterns also get a dark one-pixel ring round the digits (the "halo")
// so the time stays readable without hollowing the digits out.

#include <FastLED.h>

enum class DigitTheme : uint8_t
{
  Classic = 0, // Tetris block colours
  White,
  Colour,  // one colour of your choice
  Palette, // the current pattern's palette, flowing across the digits
  Rainbow,
  Sunset, // gold at the top to magenta at the bottom
  Fire,
  Ice,
  Shuffle, // a different theme each minute
  Count
};

class DigitPainter
{
public:
  void setTheme(DigitTheme theme);
  DigitTheme theme() const { return theme_; }
  static const char *name(DigitTheme theme);

  void setColour(CRGB colour) { colour_ = colour; }
  CRGB colour() const { return colour_; }

  // Shuffle: pick the next theme. Call at each minute change.
  void newMinute();

  // The colour for the digit pixel at (x, y), which the Tetris library drew
  // as `original`.
  CRGB colourAt(int x, int y, CRGB original) const;

  // Repaint every digit pixel on the panel in the theme, and draw the dark
  // ring round them if `halo`. Call after each pattern frame.
  void paint(bool halo) const;

private:
  DigitTheme active() const { return theme_ == DigitTheme::Shuffle ? shuffled_ : theme_; }

  DigitTheme theme_ = DigitTheme::Classic;
  DigitTheme shuffled_ = DigitTheme::Rainbow;
  CRGB colour_ = CRGB(255, 140, 0);
};

extern DigitPainter digitPainter;

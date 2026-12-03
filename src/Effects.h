#pragma once
// Effects: an off-screen LED buffer plus a toolbox of drawing effects.
//
// Patterns draw into `leds`, then call ShowFrame() to copy the buffer to the
// panel. ShowFrame() skips any pixel that belongs to the clock digits (see
// ClockMask), which is what keeps the time visible on top of the patterns.
//
// Many of these effects come from the Aurora demo in the PxMatrix examples.

#include <FastLED.h>
#include "Config.h"
#include "MatrixMath.h"

// One extra LED at index 0 to catch out-of-bounds writes (see XY()).
constexpr uint16_t NUM_LEDS = (MATRIX_WIDTH * MATRIX_HEIGHT) + 1;

class Effects
{
public:
  CRGB leds[NUM_LEDS];

  // ---- Buffer <-> panel ----------------------------------------------------
  // Copy the buffer to the panel, leaving the clock digits alone.
  void ShowFrame();
  // Copy the whole buffer to the panel, drawing over the clock too.
  void ShowFrameComplete();
  void ClearFrame();

  // ---- Transitions ----------------------------------------------------------
  // Applied by ShowFrame() as each frame goes to the panel, over the next
  // `frames` frames; `leds` itself is untouched, so patterns that build on
  // their last frame (trails) aren't affected.
  // Blend from what's in `leds` now into whatever comes next (call just
  // before switching pattern).
  void crossfadeFromCurrent(uint16_t frames);
  void fadeIn(uint16_t frames);  // from black
  void fadeOut(uint16_t frames); // to black, and stays black

  // Keep a dark one-pixel ring round the digits (set per pattern by
  // PatternManager, for busy patterns).
  void setHalo(bool on) { halo_ = on; }
  // Scale the brightness of the whole buffer down (255 = no change).
  void DimAll(byte value);

  // Write one pixel into the buffer, unless it is off-panel or part of the clock.
  void savePixel(int16_t x, int16_t y, CRGB color);

  // ---- Lines (drawn into the buffer) -----------------------------------------
  void BresenhamLine(int x0, int y0, int x1, int y1, byte colorIndex);
  void BresenhamLine(int x0, int y0, int x1, int y1, CRGB color);

  // ---- Oscillators -----------------------------------------------------------
  // Linear ramps 0-255, each moving at a different speed.
  byte osci[6] = {};
  // sin8(osci) mapped to 0..MATRIX_WIDTH-1.
  byte p[6] = {};
  void MoveOscillators();

  // ---- Kaleidoscopes (work in place on the buffer) --------------------------
  void Caleidoscope1(); // mirror the top-left quadrant into the other three
  void Caleidoscope3(); // copy one diagonal triangle onto the other

  // ---- Movement / trails -----------------------------------------------------
  // Square twister, counter-clockwise. x, y = centre, r = radius.
  void SpiralStream(int x, int y, int r, byte dimm);

  // ---- Noise -----------------------------------------------------------------
  uint32_t noise_x = 0;
  uint32_t noise_y = 0;
  uint32_t noise_z = 0;
  uint32_t noise_scale_x = 6000;
  uint32_t noise_scale_y = 6000;
  uint8_t noisesmoothing = 200;
  uint8_t noise[MATRIX_WIDTH][MATRIX_HEIGHT] = {};

  // Randomise the noise position and reset the zoom/smoothing.
  void NoiseVariablesSetup();
  // Fill `noise` with 3D Perlin noise at the current position.
  void FillNoise();

private:
  enum class Fade : uint8_t
  {
    None,
    In,
    Out,
    Cross,
  };
  void startFade(Fade fade, uint16_t frames);

  bool halo_ = false;
  Fade fade_ = Fade::None;
  uint16_t fadeFrames_ = 0;
  uint16_t fadeStep_ = 0;
  CRGB *from_ = nullptr; // crossfade source, allocated on first use
};

extern Effects effects;

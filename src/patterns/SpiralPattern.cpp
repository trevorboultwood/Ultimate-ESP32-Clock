#include "Patterns.h"
#include "Effects.h"

void SpiralPattern::start()
{
  // Range (up/down), speed (takt = ms between steps) and start point of
  // each oscillator. All count upwards to begin with.
  const unsigned long takts[5] = {42, 55, 3, 71, 89};
  const byte ups[5] = {MATRIX_WIDTH - 1, MATRIX_HEIGHT - 1, 255, MATRIX_WIDTH - 1, MATRIX_HEIGHT - 1};

  unsigned long now = millis();
  for (int i = 0; i < 5; i++)
  {
    osc_[i].takt = takts[i];
    osc_[i].lastMillis = now;
    osc_[i].count = 0;
    osc_[i].delta = 1;
    osc_[i].up = ups[i];
    osc_[i].down = 0;
  }
}

// Each oscillator counts linearly up and down at its own speed.
void SpiralPattern::updateOscillators()
{
  unsigned long now = millis();
  for (Oscillator &o : osc_)
  {
    while (now - o.lastMillis >= o.takt)
    {
      o.lastMillis += o.takt;
      o.count += o.delta;
      if (o.count == o.up || o.count == o.down)
        o.delta = -o.delta;
    }
  }
}

void SpiralPattern::draw()
{
  updateOscillators();

  // A line defined by the oscillators; the byte overload looks the colour
  // up in the palette.
  effects.BresenhamLine(osc_[3].count, // x1
                        osc_[4].count, // y1
                        osc_[0].count, // x2
                        osc_[1].count, // y2
                        (byte)osc_[2].count);

  // Twist the buffer. Params: centre x, y, radius, scale colour down.
  effects.SpiralStream(31, 15, 64, 128); // for a 64 pixel wide matrix

  effects.DimAll(250); // increase the contrast
  effects.ShowFrame();
}

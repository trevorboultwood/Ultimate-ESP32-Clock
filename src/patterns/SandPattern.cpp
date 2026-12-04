// Falling sand poured from a moving spout. The digits are solid, so sand
// piles up on and around them. When the panel gets too full, the floor
// opens and it drains away.

#include "Patterns.h"
#include "ClockMask.h"
#include "Effects.h"
#include "Palette.h"

// Start draining at this many grains, stop at the second.
static constexpr int DRAIN_START = 1900;
static constexpr int DRAIN_STOP = 300;

bool SandPattern::isFree(int x, int y) const
{
  return x >= 0 && x < MATRIX_WIDTH && y >= 0 && y < MATRIX_HEIGHT &&
         !grid_[x][y] && !clockMask.contains(x, y);
}

void SandPattern::start()
{
  memset(grid_, 0, sizeof(grid_));
  pourX_ = random(MATRIX_WIDTH);
  pourDir_ = random8() & 1 ? 0.35f : -0.35f;
  hue_ = random8();
  draining_ = false;
  leftToRight_ = false;
}

void SandPattern::step()
{
  int count = 0;
  leftToRight_ = !leftToRight_; // alternate sweep direction to avoid a bias

  for (int y = MATRIX_HEIGHT - 1; y >= 0; y--)
  {
    for (int i = 0; i < MATRIX_WIDTH; i++)
    {
      int x = leftToRight_ ? i : MATRIX_WIDTH - 1 - i;
      uint8_t grain = grid_[x][y];
      if (!grain)
        continue;
      if (clockMask.contains(x, y)) // the digits moved onto it
      {
        grid_[x][y] = 0;
        continue;
      }
      count++;

      if (y == MATRIX_HEIGHT - 1)
      {
        if (draining_)
          grid_[x][y] = 0; // falls out of the bottom
        continue;
      }

      int nx = x, ny = y;
      if (isFree(x, y + 1))
        ny = y + 1;
      else
      {
        int d = random8() & 1 ? 1 : -1;
        if (isFree(x + d, y + 1))
          nx = x + d, ny = y + 1;
        else if (isFree(x - d, y + 1))
          nx = x - d, ny = y + 1;
      }
      if (ny != y)
      {
        grid_[nx][ny] = grain;
        grid_[x][y] = 0;
      }
    }
  }

  if (!draining_ && count > DRAIN_START)
    draining_ = true;
  else if (draining_ && count < DRAIN_STOP)
    draining_ = false;
}

void SandPattern::draw()
{
  // Pour a few grains from the spout, which sweeps back and forth.
  if (!draining_)
  {
    pourX_ += pourDir_;
    if (pourX_ < 2 || pourX_ > MATRIX_WIDTH - 3)
      pourDir_ = -pourDir_;
    hue_ += 1;
    for (int i = 0; i < 2; i++)
    {
      int x = (int)pourX_ + random(-1, 2);
      if (isFree(x, 0))
        grid_[x][0] = hue_ | 1; // never 0 (= empty)
    }
  }

  // Two physics steps per frame so the sand falls at a lively pace.
  step();
  step();

  for (int y = 0; y < MATRIX_HEIGHT; y++)
    for (int x = 0; x < MATRIX_WIDTH; x++)
    {
      uint8_t grain = grid_[x][y];
      effects.leds[XY(x, y)] = grain ? ColorFromCurrentPalette(grain) : CRGB::Black;
    }

  effects.ShowFrame();
}

// Snow drifting down and settling on top of the digits and along the bottom.
// Settled snow behaves like soft sand: it falls if what's under it goes
// (e.g. the digits change) and slides off steep piles now and then.

#include "Patterns.h"
#include "ClockMask.h"
#include "Effects.h"

// When this much snow has settled, the bottom row starts melting away.
static constexpr int MAX_SETTLED = 700;

bool SnowPattern::isFree(int x, int y) const
{
  return x >= 0 && x < MATRIX_WIDTH && y >= 0 && y < MATRIX_HEIGHT &&
         !settled_[x][y] && !clockMask.contains(x, y);
}

void SnowPattern::respawn(Flake &f, bool anywhere)
{
  f.x = random(MATRIX_WIDTH * 16) / 16.0f;
  f.y = anywhere ? random(MATRIX_HEIGHT * 16) / 16.0f : -random(32) / 16.0f;
  f.speed = 0.08f + random(100) / 400.0f; // near flakes fall faster
  f.phase = random(628) / 100.0f;
}

void SnowPattern::start()
{
  memset(settled_, 0, sizeof(settled_));
  for (Flake &f : flakes_)
    respawn(f, true);
  frame_ = 0;
}

void SnowPattern::draw()
{
  frame_++;
  // A gentle wind that changes direction now and then.
  float wind = sinf(frame_ * 0.007f) * 0.25f + sinf(frame_ * 0.031f) * 0.08f;

  // ---- Settled snow: fall into gaps, slide off steep piles ----------------
  int count = 0;
  for (int y = MATRIX_HEIGHT - 2; y >= 0; y--)
  {
    for (int x = 0; x < MATRIX_WIDTH; x++)
    {
      if (!settled_[x][y])
        continue;
      if (clockMask.contains(x, y)) // the digits moved onto it
      {
        settled_[x][y] = 0;
        continue;
      }
      count++;
      int nx = x, ny = y;
      if (isFree(x, y + 1))
        ny = y + 1;
      else if (random8() < 40)
      {
        int d = random8() & 1 ? 1 : -1;
        if (isFree(x + d, y + 1) && isFree(x + d, y))
          nx = x + d, ny = y + 1;
      }
      if (nx != x || ny != y)
      {
        settled_[nx][ny] = settled_[x][y];
        settled_[x][y] = 0;
      }
    }
  }

  // Too deep: melt a little from the bottom.
  if (count > MAX_SETTLED)
    for (int i = 0; i < 3; i++)
      settled_[random(MATRIX_WIDTH)][MATRIX_HEIGHT - 1] = 0;

  // ---- Falling flakes ---------------------------------------------------------
  for (Flake &f : flakes_)
  {
    f.phase += 0.05f;
    f.x += wind * (0.5f + f.speed * 3) + sinf(f.phase) * 0.06f;
    if (f.x < 0)
      f.x += MATRIX_WIDTH;
    if (f.x >= MATRIX_WIDTH)
      f.x -= MATRIX_WIDTH;
    f.y += f.speed;

    int x = (int)f.x, y = (int)f.y;
    if (y < 0)
      continue;
    if (!isFree(x, y))
    {
      respawn(f, false); // landed inside something: start again
      continue;
    }
    if (y >= MATRIX_HEIGHT - 1 || !isFree(x, y + 1))
    {
      settled_[x][y] = 170 + random8(85); // a little texture
      respawn(f, false);
    }
  }

  // ---- Draw --------------------------------------------------------------------
  for (int y = 0; y < MATRIX_HEIGHT; y++)
  {
    // Night sky, a touch lighter near the ground.
    CRGB sky(0, y / 12, 10 + y / 4);
    for (int x = 0; x < MATRIX_WIDTH; x++)
    {
      uint8_t s = settled_[x][y];
      effects.leds[XY(x, y)] = s ? CRGB(s * 7 / 8, s * 15 / 16, s) : sky;
    }
  }
  for (const Flake &f : flakes_)
  {
    if (f.y < 0)
      continue;
    uint8_t b = 120 + (uint8_t)(f.speed * 300); // near flakes brighter
    effects.leds[XY((int)f.x, (int)f.y)] = CRGB(b, b, b);
  }

  effects.ShowFrame();
}

// Conway's Game of Life, fed by the time: the digits, and a one-pixel ring
// round them, count as permanently living cells, so the time keeps seeding
// the colony and it never dies out. The ring is never drawn, which keeps a
// dark outline round each digit so the time stays readable. Cells are
// coloured by age and leave fading trails.

#include "Patterns.h"
#include "ClockMask.h"
#include "Effects.h"
#include "Palette.h"

// A new generation every this many frames (30 fps / 3 = 10 per second).
static constexpr int FRAMES_PER_GENERATION = 3;

// The ring round the digits, rebuilt each generation (the digits can change).
static bool ring[MATRIX_WIDTH][MATRIX_HEIGHT];

static void buildRing()
{
  for (int x = 0; x < MATRIX_WIDTH; x++)
    for (int y = 0; y < MATRIX_HEIGHT; y++)
    {
      ring[x][y] = false;
      if (clockMask.contains(x, y))
        continue;
      for (int dx = -1; dx <= 1 && !ring[x][y]; dx++)
        for (int dy = -1; dy <= 1 && !ring[x][y]; dy++)
          if (clockMask.contains(x + dx, y + dy))
            ring[x][y] = true;
    }
}

bool LifePattern::alive(int x, int y) const
{
  // The panel wraps round at the edges.
  x = (x + MATRIX_WIDTH) % MATRIX_WIDTH;
  y = (y + MATRIX_HEIGHT) % MATRIX_HEIGHT;
  return age_[x][y] || ring[x][y] || clockMask.contains(x, y);
}

void LifePattern::seed(int cells)
{
  for (int i = 0; i < cells; i++)
  {
    int x = random(MATRIX_WIDTH), y = random(MATRIX_HEIGHT);
    if (!clockMask.contains(x, y) && !ring[x][y])
      age_[x][y] = 1;
  }
}

void LifePattern::start()
{
  memset(age_, 0, sizeof(age_));
  buildRing();
  seed(MATRIX_WIDTH * MATRIX_HEIGHT / 4);
  frame_ = 0;
  lastPopulation_ = 0;
  stableGenerations_ = 0;
}

void LifePattern::generation()
{
  static uint8_t next[MATRIX_WIDTH][MATRIX_HEIGHT]; // static: 4 KB, off the stack
  int population = 0;
  buildRing();

  for (int x = 0; x < MATRIX_WIDTH; x++)
  {
    for (int y = 0; y < MATRIX_HEIGHT; y++)
    {
      if (clockMask.contains(x, y) || ring[x][y])
      {
        next[x][y] = 0; // always "alive", never simulated or drawn
        continue;
      }
      int n = 0;
      for (int dx = -1; dx <= 1; dx++)
        for (int dy = -1; dy <= 1; dy++)
          if ((dx || dy) && alive(x + dx, y + dy))
            n++;

      uint8_t age = age_[x][y];
      bool lives = age ? (n == 2 || n == 3) : (n == 3);
      next[x][y] = lives ? (age < 255 ? age + 1 : 255) : 0;
      if (lives)
        population++;
    }
  }
  memcpy(age_, next, sizeof(age_));

  // Settled into still lifes and blinkers, or nearly empty: stir it up.
  if (abs(population - lastPopulation_) <= 2)
    stableGenerations_++;
  else
    stableGenerations_ = 0;
  lastPopulation_ = population;
  if (stableGenerations_ > 40 || population < 60)
  {
    seed(400);
    stableGenerations_ = 0;
  }
}

void LifePattern::draw()
{
  if (++frame_ % FRAMES_PER_GENERATION == 0)
    generation();

  effects.DimAll(200); // dead cells fade out rather than vanish

  for (int x = 0; x < MATRIX_WIDTH; x++)
    for (int y = 0; y < MATRIX_HEIGHT; y++)
    {
      if (ring[x][y])
      {
        effects.leds[XY(x, y)] = CRGB::Black; // the outline round the digits
        continue;
      }
      uint8_t age = age_[x][y];
      if (!age)
        continue;
      // Newborn cells take the bright end of the palette (white-hot on the
      // heat palette); old, stable ones settle towards the middle.
      uint8_t index = age < 20 ? 240 - age * 8 : 80;
      uint8_t brightness = age < 20 ? 255 : 170;
      effects.leds[XY(x, y)] = ColorFromCurrentPalette(index, brightness);
    }

  effects.ShowFrame();
}

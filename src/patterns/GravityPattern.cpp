// The digits are black holes. Particles stream in from the edges, slingshot
// round the numbers in curving orbits leaving light trails (coloured by
// speed), and anything that hits a digit is swallowed in a flash.
//
// Each digit (a run of columns containing clock pixels) is a point mass at
// its centre, heavier the more pixels it has - so the time itself is the
// gravity.

#include "Patterns.h"
#include "ClockMask.h"
#include "Effects.h"
#include "Palette.h"

#include <math.h>

static constexpr float GRAVITY = 4.0f;   // overall pull
static constexpr float SOFTENING = 6.0f; // stops the pull blowing up near a mass
static constexpr float MAX_SPEED = 2.2f;
static constexpr float DRAG = 0.994f;    // a little drag: orbits slowly spiral in

// Find the digits: runs of columns with clock pixels in them.
void GravityPattern::findMasses()
{
  massCount_ = 0;
  int x = 0;
  while (x < MATRIX_WIDTH && massCount_ < MAX_MASSES)
  {
    // Skip empty columns.
    auto columnPixels = [](int col, float &ySum) {
      int n = 0;
      for (int y = 0; y < MATRIX_HEIGHT; y++)
        if (clockMask.contains(col, y))
        {
          n++;
          ySum += y;
        }
      return n;
    };
    float ySum = 0;
    if (columnPixels(x, ySum) == 0)
    {
      x++;
      continue;
    }
    // A run of non-empty columns is one body.
    float xSum = 0;
    ySum = 0;
    int count = 0;
    while (x < MATRIX_WIDTH)
    {
      float colY = 0;
      int n = columnPixels(x, colY);
      if (n == 0)
        break;
      xSum += x * n;
      ySum += colY;
      count += n;
      x++;
    }
    masses_[massCount_++] = {xSum / count, ySum / count, (float)count};
  }
}

void GravityPattern::spawn(Particle &p)
{
  // From a random edge, heading roughly across the panel with a sideways
  // kick, so most end up in orbits rather than falling straight in.
  // A random distance outside the panel staggers arrivals into waves.
  int edge = random(4);
  float t = random(1000) / 1000.0f * MATRIX_WIDTH;
  float out = 1 + random(10);
  float speed = 0.3f + random(60) / 100.0f;
  float side = (random(200) - 100) / 120.0f;
  switch (edge)
  {
  case 0: p.x = t, p.y = -out, p.vx = side, p.vy = speed; break;
  case 1: p.x = t, p.y = MATRIX_HEIGHT + out, p.vx = side, p.vy = -speed; break;
  case 2: p.x = -out, p.y = t, p.vx = speed, p.vy = side; break;
  default: p.x = MATRIX_WIDTH + out, p.y = t, p.vx = -speed, p.vy = side; break;
  }
}

void GravityPattern::start()
{
  findMasses();
  for (Particle &p : particles_)
    spawn(p);
  flashCount_ = 0;
  frame_ = 0;
  effects.ClearFrame();
}

void GravityPattern::draw()
{
  if (++frame_ % 15 == 0)
    findMasses(); // the digits may have changed

  effects.DimAll(238); // long light trails

  for (Particle &p : particles_)
  {
    float ax = 0, ay = 0;
    for (int i = 0; i < massCount_; i++)
    {
      float dx = masses_[i].x - p.x, dy = masses_[i].y - p.y;
      float r2 = dx * dx + dy * dy + SOFTENING;
      float pull = GRAVITY * masses_[i].mass / 100 / r2;
      float r = sqrtf(r2);
      ax += pull * dx / r;
      ay += pull * dy / r;
    }
    p.vx = (p.vx + ax) * DRAG;
    p.vy = (p.vy + ay) * DRAG;
    float speed = sqrtf(p.vx * p.vx + p.vy * p.vy);
    if (speed > MAX_SPEED)
    {
      p.vx *= MAX_SPEED / speed;
      p.vy *= MAX_SPEED / speed;
      speed = MAX_SPEED;
    }
    p.x += p.vx;
    p.y += p.vy;

    int x = (int)p.x, y = (int)p.y;
    if (clockMask.contains(x, y))
    {
      // Swallowed: a flash where it hit, and a new particle from the edge.
      if (flashCount_ < MAX_FLASHES)
        flashes_[flashCount_++] = {(uint8_t)x, (uint8_t)y, 255};
      spawn(p);
      continue;
    }
    if (p.x < -12 || p.x > MATRIX_WIDTH + 12 || p.y < -12 || p.y > MATRIX_HEIGHT + 12)
    {
      spawn(p); // flung out of the system
      continue;
    }
    if (x >= 0 && x < MATRIX_WIDTH && y >= 0 && y < MATRIX_HEIGHT)
    {
      // Accretion-disk colours: slow drifters deep blue, then purple and
      // pink as they speed up, the fastest (diving in) white-hot.
      float s = min(1.0f, speed / 1.4f); // most particles drift at 0.3-1.4
      uint8_t hue = 150 + s * 100;
      uint8_t saturation = 255 - s * s * 190;
      effects.leds[XY(x, y)] += CHSV(hue, saturation, 255);
    }
  }

  // Flashes where particles were swallowed, fading over a few frames.
  int kept = 0;
  for (int i = 0; i < flashCount_; i++)
  {
    Flash &f = flashes_[i];
    for (int dy = -1; dy <= 1; dy++)
      for (int dx = -1; dx <= 1; dx++)
      {
        int x = f.x + dx, y = f.y + dy;
        if (x >= 0 && x < MATRIX_WIDTH && y >= 0 && y < MATRIX_HEIGHT)
        {
          uint8_t b = (dx || dy) ? f.life / 2 : f.life;
          effects.leds[XY(x, y)] += CRGB(b, b, b);
        }
      }
    if (f.life > 50)
    {
      f.life -= 50;
      flashes_[kept++] = f;
    }
  }
  flashCount_ = kept;

  effects.ShowFrame();
}

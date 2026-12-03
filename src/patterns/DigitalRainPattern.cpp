// Green "digital rain" falling in columns. When a stream reaches a digit it
// slides sideways around it, like water round a rock.

#include "Patterns.h"
#include "ClockMask.h"
#include "Effects.h"

static bool blocked(int x, int y)
{
  return x < 0 || x >= MATRIX_WIDTH || clockMask.contains(x, y);
}

void DigitalRainPattern::start()
{
  for (Drop &d : drops_)
    d.active = false;
  effects.ClearFrame();
}

void DigitalRainPattern::draw()
{
  effects.DimAll(215); // trails fade behind each stream

  for (Drop &d : drops_)
  {
    if (!d.active)
    {
      if (random8() < 12) // start a new stream now and then
      {
        d.active = true;
        d.x = random(MATRIX_WIDTH);
        d.y = -random(8);
        d.speed = 0.35f + random(100) / 160.0f;
        d.side = random8() & 1 ? 1 : -1;
      }
      continue;
    }

    float target = d.y + d.speed;
    while (d.active && (int)d.y < (int)target)
    {
      int y = (int)d.y;
      if (y + 1 >= MATRIX_HEIGHT)
      {
        d.active = false;
        break;
      }
      if (blocked(d.x, y + 1))
      {
        // A digit below: flow round it, preferring this stream's side.
        if (!blocked(d.x + d.side, y) && !blocked(d.x + d.side, y + 1))
          d.x += d.side;
        else if (!blocked(d.x - d.side, y) && !blocked(d.x - d.side, y + 1))
          d.x -= d.side, d.side = -d.side;
        else
        {
          d.active = false; // nowhere to go
          break;
        }
      }
      d.y += 1;
      if (d.y >= 0)
        effects.leds[XY(d.x, (int)d.y)] = CRGB(0, 230, 60); // trail
    }
    d.y = target;

    if (d.active && d.y >= 0)
      effects.leds[XY(d.x, (int)d.y)] = CRGB(190, 255, 200); // bright head
  }

  // The odd flickering glyph in the trails.
  for (int i = 0; i < 6; i++)
  {
    CRGB &led = effects.leds[XY(random(MATRIX_WIDTH), random(MATRIX_HEIGHT))];
    if (led.g > 40)
      led = CRGB(0, 255, 90);
  }

  effects.ShowFrame();
}

#include "Demo.h"
#include "Config.h"
#include "DigitTheme.h"
#include "Settings.h"
#include "patterns/PatternManager.h"

#include <Arduino.h>

// The tour, in order: open and close on the wildest one.
static const char *const TOUR[] = {
    "Gravity", "Sand", "Life", "Digital rain", "Snow", "Sky", "Plasma caleidoscope", "Caleidoscope",
    "Spiro", "Cube", "Noise", "Radar", "Spiral", "Analog clock", "Gravity",
};
static constexpr int TOUR_LENGTH = sizeof(TOUR) / sizeof(TOUR[0]);

static bool active = false;
static int step = 0;
static uint32_t nextMs = 0;

void demoStart()
{
  active = true;
  step = 0;
  nextMs = millis();
  Serial.println("Show off: starting");
}

void demoStop()
{
  if (!active)
    return;
  active = false;
  digitPainter.setTheme((DigitTheme)settings.digitTheme); // the saved theme
  Serial.println("Show off: done");
}

bool demoActive()
{
  return active;
}

void demoTick()
{
  // Subtraction keeps this right when millis() wraps.
  if (!active || (int32_t)(millis() - nextMs) < 0)
    return;

  if (step >= TOUR_LENGTH)
  {
    demoStop();
    return;
  }

  int index = patterns.find(TOUR[step++]);
  if (index >= 0)
  {
    // A random theme for each one (any but Classic and Shuffle).
    digitPainter.setTheme((DigitTheme)random((int)DigitTheme::White, (int)DigitTheme::Shuffle));
    // The normal "Show" path: crossfade, digits stay put, and minute changes
    // update them in place instead of interrupting the tour.
    patterns.requestShow(index);
  }
  nextMs = millis() + DEMO_PATTERN_MS;
}

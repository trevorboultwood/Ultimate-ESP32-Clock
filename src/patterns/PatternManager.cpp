#include "PatternManager.h"
#include "Patterns.h"
#include "Effects.h"
#include "Palette.h"
#include <strings.h>

PatternManager patterns;

static RadarPattern radarPattern;
static DriftPattern driftPattern;
static PlasmaPattern plasmaPattern;
static SnakePattern snakePattern;
static InfinityPattern infinityPattern;
static SpiralPattern spiralPattern;
static SpiroPattern spiroPattern;
static CubePattern cubePattern;
static CaleidoscopePattern caleidoscopePattern;
static AnalogClockPattern analogClockPattern;
static PlasmaCaleidoscopePattern plasmaCaleidoscopePattern;
static NoisePattern noisePattern;

// The order patterns are shown in.
static Pattern *const playlist[] = {
    &radarPattern,
    &driftPattern,
    &plasmaPattern,
    &snakePattern,
    &infinityPattern,
    &spiralPattern,
    &spiroPattern,
    &cubePattern,
    &caleidoscopePattern,
    &analogClockPattern,
    &plasmaCaleidoscopePattern,
    &noisePattern,
};
static const int playlistLength = sizeof(playlist) / sizeof(playlist[0]);

Pattern &PatternManager::current()
{
  return *playlist[index_];
}

Pattern &PatternManager::at(int index)
{
  return *playlist[index];
}

int PatternManager::count() const
{
  return playlistLength;
}

int PatternManager::find(const char *name) const
{
  for (int i = 0; i < playlistLength; i++)
    if (strcasecmp(playlist[i]->name(), name) == 0)
      return i;
  return -1;
}

void PatternManager::next()
{
  select(index_ + 1);
}

void PatternManager::previous()
{
  select(index_ - 1);
}

void PatternManager::select(int index)
{
  effects.ClearFrame();

  index_ = ((index % playlistLength) + playlistLength) % playlistLength;

  Serial.print("Pattern: ");
  Serial.println(current().name());

  current().start();
}

void PatternManager::drawFrame()
{
  current().draw();

  if (++frames_ >= PALETTE_CHANGE_FRAMES)
  {
    frames_ = 0;
    pickRandomPalette();
  }
}

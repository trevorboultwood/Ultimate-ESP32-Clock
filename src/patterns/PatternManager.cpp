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
static SnowPattern snowPattern;
static SandPattern sandPattern;
static LifePattern lifePattern;
static DigitalRainPattern digitalRainPattern;
static SkyPattern skyPattern;
static GravityPattern gravityPattern;

// The order patterns are shown in. New patterns go at the end: the
// dashboard's on/off settings are saved by position.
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
    &snowPattern,
    &sandPattern,
    &lifePattern,
    &digitalRainPattern,
    &skyPattern,
    &gravityPattern,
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
  // The next enabled pattern after the current one.
  for (int step = 1; step <= playlistLength; step++)
  {
    int index = (index_ + step) % playlistLength;
    if (isEnabled(index))
    {
      select(index);
      return;
    }
  }
  select(index_ + 1); // none enabled: just carry on in order
}

void PatternManager::requestShow(int index)
{
  if (index >= 0 && index < playlistLength)
    requested_ = index;
}

int PatternManager::takeRequest()
{
  int index = requested_;
  requested_ = -1;
  return index;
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

  effects.setHalo(current().needsHalo());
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

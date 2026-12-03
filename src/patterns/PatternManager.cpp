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

  current().start();
}

void PatternManager::update()
{
  uint32_t now = millis();
  if (now - lastFrameMs_ >= PATTERN_FRAME_MS)
  {
    // Step the schedule rather than restarting it from `now`, so small
    // delays don't add up (that ran at 29 fps instead of 30)...
    lastFrameMs_ += PATTERN_FRAME_MS;
    // ...but after a slow frame, don't draw a burst of frames to catch up.
    if (now - lastFrameMs_ >= PATTERN_FRAME_MS)
      lastFrameMs_ = now;
    drawFrame();
    fpsFrames_++;
  }

  if (now - fpsStartMs_ >= 5000)
  {
    lastFps_ = fpsFrames_ * 1000UL / (now - fpsStartMs_);
    Serial.printf("patterns: %lu frames/s (%s)\n", (unsigned long)lastFps_, current().name());
    fpsFrames_ = 0;
    fpsStartMs_ = now;
  }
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

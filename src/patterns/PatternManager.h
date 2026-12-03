#pragma once
// Owns the list of background patterns and cycles through them, one per
// minute (each time the Tetris clock finishes animating a new time).

#include <stdint.h>
#include "Pattern.h"

class PatternManager
{
public:
  // Move on to the next enabled pattern and start it.
  void next();

  // Ask for a pattern to be shown now (from the web dashboard). loop()
  // picks it up with takeRequest(), so the switch happens between frames.
  void requestShow(int index);
  // The requested pattern index, once, or -1 if none.
  int takeRequest();

  // Which patterns next() cycles through: bit i = pattern i. If none are
  // enabled, all are used.
  void setEnabled(uint32_t mask) { enabled_ = mask; }
  uint32_t enabled() const { return enabled_; }
  bool isEnabled(int index) const { return enabled_ & (1UL << index); }

  // Frames drawn per second over the last 5 seconds.
  uint32_t fps() const { return lastFps_; }
  void previous();

  // Jump straight to a pattern (wraps around) and start it.
  void select(int index);

  // Index of the pattern called `name` (case-insensitive), or -1.
  int find(const char *name) const;

  int count() const;
  int index() const { return index_; }

  // Call every loop(): draws the next frame once PATTERN_FRAME_MS has passed,
  // and prints the frame rate actually achieved every 5 seconds.
  void update();

  // Draw one frame of the current pattern right now. Also changes palette
  // now and then. (The emulator paces frames itself and calls this.)
  void drawFrame();

  Pattern &current();
  Pattern &at(int index);

private:
  // Starts on the cube, so the first next() lands on the caleidoscope.
  int index_ = 7;
  uint16_t frames_ = 0;
  uint32_t lastFrameMs_ = 0;
  uint32_t fpsFrames_ = 0;
  uint32_t fpsStartMs_ = 0;
  uint32_t lastFps_ = 0;
  uint32_t enabled_ = 0xFFFFFFFF;
  int requested_ = -1;
};

extern PatternManager patterns;

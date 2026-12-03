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

  void previous();

  // Jump straight to a pattern (wraps around) and start it.
  void select(int index);

  // Index of the pattern called `name` (case-insensitive), or -1.
  int find(const char *name) const;

  int count() const;
  int index() const { return index_; }

  // Draw one frame of the current pattern. Also changes palette now and
  // then. Called every PATTERN_FRAME_MS by the drawing task on core 0
  // (Renderer.cpp), or by the emulator.
  void drawFrame();

  Pattern &current();
  Pattern &at(int index);

private:
  // Starts on the cube, so the first next() lands on the caleidoscope.
  int index_ = 7;
  uint16_t frames_ = 0;
  uint32_t enabled_ = 0xFFFFFFFF;
  int requested_ = -1;
};

extern PatternManager patterns;

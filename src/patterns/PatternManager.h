#pragma once
// Owns the list of background patterns and cycles through them, one per
// minute (each time the Tetris clock finishes animating a new time).

#include <stdint.h>
#include "Pattern.h"

class PatternManager
{
public:
  // Move on to the next pattern and start it.
  void next();
  void previous();

  // Jump straight to a pattern (wraps around) and start it.
  void select(int index);

  // Index of the pattern called `name` (case-insensitive), or -1.
  int find(const char *name) const;

  int count() const;
  int index() const { return index_; }

  // Draw one frame of the current pattern. Also changes palette now and then.
  void drawFrame();

  Pattern &current();
  Pattern &at(int index);

private:
  // Starts on the cube, so the first next() lands on the caleidoscope.
  int index_ = 7;
  uint16_t frames_ = 0;
};

extern PatternManager patterns;

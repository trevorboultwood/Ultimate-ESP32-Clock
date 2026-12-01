#pragma once
// Base class for the background patterns shown behind the clock.
//
// To add a pattern: subclass this in a new file in src/patterns/, declare
// it in Patterns.h, and add it to the list in PatternManager.cpp.

class Pattern
{
public:
  virtual ~Pattern() = default;

  virtual const char *name() const = 0;

  // Called each time the pattern becomes the active one.
  virtual void start() {}

  // Draw one frame. Called repeatedly from loop().
  virtual void draw() = 0;

  // Draw the clock digits as outlines while this pattern runs
  // (for busy, full-screen patterns).
  virtual bool outlinesClock() const { return false; }

  // Whether the blinking colon should be drawn over this pattern.
  virtual bool showsColon() const { return true; }
};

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

  // Keep a dark one-pixel ring round the digits while this pattern runs, so
  // the time stays readable over busy, full-screen patterns.
  virtual bool needsHalo() const { return false; }

  // Whether the blinking colon should be drawn over this pattern.
  virtual bool showsColon() const { return true; }
};

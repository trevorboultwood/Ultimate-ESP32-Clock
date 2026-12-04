#pragma once
// Draws the background patterns in their own task on core 0.
//
// Core 1 runs the panel refresh interrupt (well over half of it) plus
// loop(): the clock, WiFi updates and the web dashboard. Core 0 only had
// the WiFi stack, so patterns get almost a whole core here.
//
// Both cores touch the panel image, the digit mask (clockMask) and the
// patterns, so anything in loop() that changes them must hold the lock.
// Pattern drawing pauses on its own while the digits are falling.

#include <stdint.h>

// Start the drawing task. Call at the end of setup().
void rendererBegin();

// Hold while changing patterns, effects, clockMask or the clock face from
// loop(). Blocks until the frame being drawn is finished.
void rendererLock();
void rendererUnlock();

// Stop drawing for good (before an OTA update).
void rendererStop();

// Frames drawn per second over the last 5 seconds.
uint32_t rendererFps();

// RAII helper: { RendererLock lock; ... }
struct RendererLock
{
  RendererLock() { rendererLock(); }
  ~RendererLock() { rendererUnlock(); }
};

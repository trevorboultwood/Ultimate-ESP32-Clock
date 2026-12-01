#pragma once
// The falling-block (Tetris) clock face.
//
// Based on Brian Lough's WiFi Tetris Clock:
// https://github.com/witnessmenow/WiFi-Tetris-Clock

#include <TetrisMatrixDraw.h>
#include "MaskedDisplay.h"

class TetrisClock
{
public:
  TetrisClock();

  // Static "Connecting" message shown while waiting for the time.
  void showConnecting();

  // Animate `text` falling into place. Blocks until finished, then switches
  // to clock mode.
  void playIntro(const char *text);

  // Call every loop(). Once a second this checks the time (starting a new
  // animation when the minute changes) and blinks the colon.
  void update(bool colonAllowed);

  bool isAnimating() const { return !finished_; }

  // Draw the next animation frame if one is due. Call every loop() while
  // isAnimating() is true.
  void animate();

  // Returns true once each time a time animation completes.
  bool takeJustFinished();

  // Redraw the digits as white outlines with black centres, so a busy
  // background shows through them.
  void outlineDigits();

private:
  void refreshTime();
  void drawColon();
  void copyFrameToDisplay();

  // Animation frames are built here off-screen, then copied to the panel in
  // one pass. Clearing and redrawing the panel directly flickers, because
  // the refresh interrupt can show the half-drawn frame.
  GFXcanvas16 frame_;

  // The Tetris library draws through this, so the digit pixels end up in
  // clockMask and the background patterns leave them alone.
  MaskedDisplay gfx_;
  TetrisMatrixDraw digits_;     // main clock
  TetrisMatrixDraw amPmM_;      // the "M" of AM/PM
  TetrisMatrixDraw amPmLetter_; // the "A" or "P" of AM/PM

  bool introMode_ = true;
  bool finished_ = false;
  bool justFinished_ = false;
  bool showColon_ = true;
  uint32_t lastFrameMs_ = 0;
  uint32_t lastTickMs_ = 0;
  String lastTime_;
  String lastAmPm_;
};

extern TetrisClock tetrisClock;

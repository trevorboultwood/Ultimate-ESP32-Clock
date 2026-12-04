#pragma once
// The falling-block (Tetris) clock face.
//
// Based on Brian Lough's WiFi Tetris Clock:
// https://github.com/witnessmenow/WiFi-Tetris-Clock

#include <TetrisMatrixDraw.h>
#include <vector>
#include "Config.h"
#include "MaskedDisplay.h"

// How a new minute arrives: Tetris blocks dropping into place, or the old
// digits crumbling and the new time pouring in as sand.
enum class ClockStyle : uint8_t
{
  Tetris = 0,
  Sand = 1,
};

class TetrisClock
{
public:
  TetrisClock();

  void setStyle(ClockStyle style);
  ClockStyle style() const { return style_; }

  // Static "Connecting" message shown while waiting for the time.
  void showConnecting();

  // Animate `text` falling into place. Blocks until finished, then switches
  // to clock mode.
  void playIntro(const char *text);

  // Call every loop(). Once a second this checks the time (starting a new
  // animation when the minute changes) and blinks the colon.
  void update(bool colonAllowed);

  bool isAnimating() const { return !finished_; }

  // True when update() has its once-a-second work to do, or a minute
  // change's fall is due to start (after the pattern has faded out).
  bool updateDue() const { return millis() - lastTickMs_ >= 1000 || fallDue(); }

  // True when an animation just finished or the digits were redrawn, i.e.
  // takeJustFinished() / takeRedrawn() have something for loop().
  bool hasNews() const { return justFinished_ || redrawn_; }

  // Draw the next animation frame if one is due. Call every loop() while
  // isAnimating() is true.
  void animate();

  // Returns true once each time a time animation completes.
  bool takeJustFinished();

  // 12-hour (with AM/PM) or 24-hour digits. Takes effect within a second.
  void setTwelveHour(bool twelveHour);
  bool twelveHour() const { return twelveHour_; }

  // Drop the digits in again within a second, as if the minute had changed
  // (e.g. after a timezone change).
  void replay();

  // Put the current digits in place immediately, skipping the fall (and
  // finishing one that's in progress). Only the digit pixels are drawn, so
  // the pattern behind them keeps running.
  void finishNow();

  // For the next `ms`, a minute change updates the digits in place with
  // finishNow() instead of the fall, and doesn't move to the next pattern.
  void quietFor(uint32_t ms);

  // True once after finishNow() redrew the digits.
  bool takeRedrawn();

private:
  void refreshTime();
  void drawColon();
  void copyFrameToDisplay();
  void drawThemed(int x, int y, uint16_t rgb565);
  bool drawFrameOffscreen();
  int digitsX() const;

  // Sand clock face.
  struct Pixel
  {
    uint8_t x, y;
    uint16_t color;
  };
  struct Grain
  {
    uint8_t x, target; // column, and the row it settles on (new digits)
    uint16_t color;
    float y, speed;
    int16_t delay; // frames before it starts falling
    bool done;
  };
  bool fallDue() const;
  void startFall();

  bool fallPending_ = false; // the pattern is fading out before the fall
  uint32_t fallRequestMs_ = 0;

  void rememberShown();
  void startSand();
  bool stepSand();
  void stopSand();

  ClockStyle style_ = ClockStyle::Tetris;
  bool sandActive_ = false;
  std::vector<Pixel> shown_; // the digits on screen, which crumble next
  std::vector<Grain> oldGrains_, newGrains_;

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

  bool twelveHour_ = TWELVE_HOUR_FORMAT;
  bool introMode_ = true;
  bool finished_ = false;
  bool justFinished_ = false;
  bool redrawn_ = false;
  bool showColon_ = true;
  uint32_t quietStartMs_ = 0;
  uint32_t quietMs_ = 0; // 0 = not quiet
  uint32_t lastFrameMs_ = 0;
  uint32_t lastTickMs_ = 0;
  String lastTime_;
  String lastAmPm_;
};

extern TetrisClock tetrisClock;

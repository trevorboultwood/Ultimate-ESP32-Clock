#include "TetrisClock.h"
#include "ClockMask.h"
#include "Config.h"
#include "DigitTheme.h"
#include "Display.h"
#include "Effects.h"
#include "LocalTime.h"

TetrisClock tetrisClock;

// Where the digits sit. y was moved down 15 from the original 26 to centre
// the time on a 64-pixel-tall panel. In 12-hour mode the digits shift left
// to make room for AM/PM on the right.
static constexpr int DIGITS_X_12H = -6;
static constexpr int DIGITS_X_24H = 2;
static constexpr int DIGITS_Y = 41;
static constexpr int AMPM_X = 56;
static constexpr int AMPM_M_Y = 40;
static constexpr int AMPM_LETTER_Y = 30;
static constexpr int DIGIT_SCALE = 2;

TetrisClock::TetrisClock()
    : frame_(MATRIX_WIDTH, MATRIX_HEIGHT), gfx_(display, clockMask),
      digits_(gfx_), amPmM_(gfx_), amPmLetter_(gfx_)
{
}

void TetrisClock::showConnecting()
{
  const int x = 5, y = 10;
  const char *letters[] = {"C", "o", "n", "n", "e", "c", "t", "i", "n", "g"};
  const int offsets[] = {0, 5, 11, 17, 22, 27, 32, 37, 42, 47};
  const uint16_t colors[] = {
      digits_.tetrisCYAN, digits_.tetrisMAGENTA, digits_.tetrisYELLOW, digits_.tetrisGREEN,
      digits_.tetrisBLUE, digits_.tetrisRED, digits_.tetrisWHITE, digits_.tetrisMAGENTA,
      digits_.tetrisYELLOW, digits_.tetrisGREEN};

  for (int i = 0; i < 10; i++)
    digits_.drawChar(letters[i], x + offsets[i], y, colors[i]);
}

void TetrisClock::playIntro(const char *text)
{
  introMode_ = true;
  finished_ = false;
  digits_.setText(text);

  while (!finished_)
  {
    animate();
    delay(1);
  }
  delay(2000);

  introMode_ = false;
  digits_.scale = DIGIT_SCALE;
}

void TetrisClock::update(bool colonAllowed)
{
  if (fallDue())
    startFall();

  uint32_t now = millis();
  // Written as a subtraction so it keeps working when millis() wraps
  // around after ~49 days.
  if (now - lastTickMs_ < 1000)
    return;
  lastTickMs_ = now;

  refreshTime();
  showColon_ = !showColon_;

  if (!isAnimating() && colonAllowed)
    drawColon();
}

void TetrisClock::setTwelveHour(bool twelveHour)
{
  if (twelveHour == twelveHour_)
    return;
  twelveHour_ = twelveHour;
  replay();
}

void TetrisClock::replay()
{
  // Forget what's shown, so the next once-a-second check redraws it all.
  lastTime_ = "";
  lastAmPm_ = "";
}

int TetrisClock::digitsX() const
{
  return twelveHour_ ? DIGITS_X_12H : DIGITS_X_24H;
}

void TetrisClock::refreshTime()
{
  String time;
  if (twelveHour_)
  {
    // "1:15" or "11:15" (12 hour, no leading 0). Pad to a fixed width so
    // the digits don't jump around.
    time = localTime.dateTime("g:i");
    if (time.length() == 4)
      time = " " + time;

    String amPm = localTime.dateTime("A");
    if (amPm != lastAmPm_)
    {
      Serial.println(amPm);
      lastAmPm_ = amPm;
      amPmM_.setText("M", FORCE_REFRESH);
      amPmLetter_.setText(amPm.substring(0, 1), FORCE_REFRESH);
    }
  }
  else
  {
    // "01:15" or "22:15" (24 hour with leading 0).
    time = localTime.dateTime("H:i");
  }

  if (time != lastTime_)
  {
    Serial.println(time);
    lastTime_ = time;
    digits_.setTime(time, FORCE_REFRESH);

    // Just after "Show" on the dashboard: update the digits in place, so
    // the chosen pattern keeps running. Otherwise, the falling blocks.
    // (Subtraction keeps this right when millis() wraps.)
    if (millis() - quietStartMs_ < quietMs_)
      finishNow();
    else
    {
      // Fade the pattern out first; update() starts the fall once it's dark.
      effects.fadeOut(FADE_OUT_FRAMES);
      fallPending_ = true;
      fallRequestMs_ = millis();
    }
  }
}

bool TetrisClock::fallDue() const
{
  return fallPending_ && millis() - fallRequestMs_ >= FADE_OUT_FRAMES * PATTERN_FRAME_MS;
}

void TetrisClock::startFall()
{
  fallPending_ = false;
  digitPainter.newMinute(); // Shuffle theme: pick this minute's look
  if (style_ == ClockStyle::Sand && !introMode_)
    startSand();
  finished_ = false; // start the animation
}

void TetrisClock::setStyle(ClockStyle style)
{
  style_ = style;
}

void TetrisClock::animate()
{
  uint32_t now = millis();
  if (now - lastFrameMs_ < (sandActive_ ? SAND_FRAME_MS : TETRIS_FRAME_MS))
    return;
  lastFrameMs_ = now;

  bool done;
  if (sandActive_)
    done = stepSand();
  else
  {
    done = drawFrameOffscreen();
    copyFrameToDisplay();
  }

  if (done)
  {
    stopSand();
    rememberShown();
  }
  finished_ = done;
  if (done && !introMode_)
    justFinished_ = true;
}

// ---- Sand clock face ------------------------------------------------------------

// Which pixels make up the digits on screen now, with their colours - they
// become the grains that crumble away at the next minute.
void TetrisClock::rememberShown()
{
  shown_.clear();
  const uint16_t *pixels = frame_.getBuffer();
  for (int y = 0; y < MATRIX_HEIGHT; y++)
    for (int x = 0; x < MATRIX_WIDTH; x++)
      if (clockMask.contains(x, y))
        shown_.push_back({(uint8_t)x, (uint8_t)y, pixels[y * MATRIX_WIDTH + x]});
}

void TetrisClock::startSand()
{
  // Where everything has to end up: run the falling blocks to the end
  // off-screen. That leaves the final digits in frame_ and clockMask.
  bool done = false;
  for (int step = 0; step < 2000 && !done; step++)
    done = drawFrameOffscreen();

  // The old digits crumble first, in a random order...
  oldGrains_.clear();
  for (const Pixel &p : shown_)
    oldGrains_.push_back({p.x, p.y, p.color, (float)p.y, 0, (int16_t)random(0, 14), false});

  // ...then the new time pours in, filling each digit from the bottom up.
  newGrains_.clear();
  const uint16_t *pixels = frame_.getBuffer();
  for (int y = 0; y < MATRIX_HEIGHT; y++)
    for (int x = 0; x < MATRIX_WIDTH; x++)
      if (clockMask.contains(x, y))
      {
        int16_t delay = 16 + (MATRIX_HEIGHT - y) + random(0, 3);
        newGrains_.push_back({(uint8_t)x, (uint8_t)y, pixels[y * MATRIX_WIDTH + x], -1.0f - random(0, 6), 0,
                              delay, false});
      }

  sandActive_ = true;
}

// One frame of the sand animation. Returns true once it's all settled.
bool TetrisClock::stepSand()
{
  frame_.fillScreen(0);
  bool busy = false;

  for (Grain &g : oldGrains_)
  {
    if (g.done)
      continue;
    if (g.delay > 0)
      g.delay--;
    else
    {
      g.speed += 0.22f;
      g.y += g.speed;
    }
    if (g.y >= MATRIX_HEIGHT)
    {
      g.done = true;
      continue;
    }
    frame_.drawPixel(g.x, (int)g.y, g.color);
    busy = true;
  }

  for (Grain &g : newGrains_)
  {
    if (!g.done)
    {
      busy = true;
      if (g.delay > 0)
      {
        g.delay--;
        continue;
      }
      g.speed += 0.16f;
      g.y += g.speed;
      if (g.y >= g.target)
      {
        g.y = g.target;
        g.done = true;
      }
    }
    if (g.y >= 0)
      frame_.drawPixel(g.x, (int)g.y, g.color);
  }

  copyFrameToDisplay();
  return !busy;
}

void TetrisClock::stopSand()
{
  sandActive_ = false;
  // Give the memory back until the next minute.
  std::vector<Grain>().swap(oldGrains_);
  std::vector<Grain>().swap(newGrains_);
}

// Draws the next animation step into frame_ and rebuilds clockMask from it.
// Returns true once everything has landed.
bool TetrisClock::drawFrameOffscreen()
{
  // Each frame is drawn from scratch. Clearing the mask too means that once
  // the animation finishes, the mask holds exactly the final digits.
  frame_.fillScreen(0);
  clockMask.clear();
  gfx_.setTarget(frame_);

  bool done;
  if (introMode_)
  {
    done = digits_.drawText(1, 21);
  }
  else if (twelveHour_)
  {
    bool digitsDone = digits_.drawNumbers(digitsX(), DIGITS_Y, showColon_);
    bool mDone = amPmM_.drawText(AMPM_X, AMPM_M_Y);
    // Only drop the top letter once the bottom one has landed.
    bool letterDone = mDone && amPmLetter_.drawText(AMPM_X, AMPM_LETTER_Y);
    done = digitsDone && mDone && letterDone;
  }
  else
  {
    done = digits_.drawNumbers(digitsX(), DIGITS_Y, showColon_);
  }

  // Back to drawing straight on the panel (colon blink, "Connecting").
  gfx_.setTarget(display);
  return done;
}

void TetrisClock::finishNow()
{
  if (introMode_ || lastTime_.isEmpty())
    return;
  stopSand();           // in case the sand was mid-pour...
  fallPending_ = false; // ...or a fall was about to start

  // Restart the fall for the current time, then run every step at once,
  // off-screen.
  digits_.setTime(lastTime_, true);
  if (twelveHour_)
  {
    amPmM_.setText("M", true);
    amPmLetter_.setText(lastAmPm_.substring(0, 1), true);
  }

  static ClockMask before; // static: 4 KB is a lot for the loop task's stack
  before = clockMask;

  bool done = false;
  for (int step = 0; step < 2000 && !done; step++)
    done = drawFrameOffscreen();

  // Copy only the digits, old and new: new digit pixels appear, old ones go
  // black (the pattern paints over them on its next frame, now that they're
  // no longer masked), and the rest of the pattern is left alone.
  const uint16_t *pixels = frame_.getBuffer();
  for (int y = 0; y < MATRIX_HEIGHT; y++)
    for (int x = 0; x < MATRIX_WIDTH; x++)
      if (clockMask.contains(x, y) || before.contains(x, y))
        drawThemed(x, y, pixels[y * MATRIX_WIDTH + x]);

  rememberShown();
  finished_ = true;
  justFinished_ = false; // the pattern doesn't change
  redrawn_ = true;
}

void TetrisClock::quietFor(uint32_t ms)
{
  quietStartMs_ = millis();
  quietMs_ = ms;
}

bool TetrisClock::takeRedrawn()
{
  bool result = redrawn_;
  redrawn_ = false;
  return result;
}

// Every pixel goes straight from its old colour to its new one, so the panel
// never shows a blank or half-drawn frame - at worst the top of one frame
// with the bottom of the previous one for a couple of milliseconds.
void TetrisClock::copyFrameToDisplay()
{
  const uint16_t *pixels = frame_.getBuffer();
  for (int y = 0; y < MATRIX_HEIGHT; y++)
    for (int x = 0; x < MATRIX_WIDTH; x++)
      drawThemed(x, y, pixels[y * MATRIX_WIDTH + x]);
}

// A pixel of the clock frame onto the panel, in the digit colour theme.
// Black (the background) stays black.
void TetrisClock::drawThemed(int x, int y, uint16_t rgb565)
{
  if (rgb565 == 0)
  {
    display.drawPixel(x, y, 0);
    return;
  }
  uint8_t r = (rgb565 >> 11) & 0x1F, g = (rgb565 >> 5) & 0x3F, b = rgb565 & 0x1F;
  CRGB original((r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2));
  CRGB c = digitPainter.colourAt(x, y, original);
  display.drawPixelRGB888(x, y, c.r, c.g, c.b);
}

bool TetrisClock::takeJustFinished()
{
  bool result = justFinished_;
  justFinished_ = false;
  return result;
}

void TetrisClock::drawColon()
{
  // Adjusted for the height the blocks fall from.
  int y = DIGITS_Y - (TETRIS_Y_DROP_DEFAULT * digits_.scale);

  // Drawn every second; black makes it look like it's been cleared. In the
  // digit theme's colour, so it doesn't flash white before the next frame
  // repaints it.
  uint16_t colour = digits_.tetrisBLACK;
  if (showColon_)
  {
    CRGB c = digitPainter.colourAt(MATRIX_WIDTH / 2, y, CRGB::White);
    colour = display.color565(c.r, c.g, c.b);
  }
  digits_.drawColon(digitsX(), y, colour);
}


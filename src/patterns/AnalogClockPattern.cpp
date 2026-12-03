// Analogue clock face, adapted from gentschi's 64x64 analog clock:
// https://github.com/gentschi/64x64_analog_clock

#include "Patterns.h"
#include "ClockMask.h"
#include "Display.h"
#include "Effects.h"
#include "LocalTime.h"

static constexpr int CX = 32;
static constexpr int CY = 32;
static constexpr int SECOND_HAND = 28; // hand lengths in pixels
static constexpr int MINUTE_HAND = 26;
static constexpr int HOUR_HAND = 20;

static float deg2rad(float deg)
{
  return deg * PI / 180;
}

// End point of a hand pointing at `degrees` (0 = 3 o'clock, like sin/cos).
static void handEnd(int length, float degrees, int &x, int &y)
{
  x = length * cos(deg2rad(degrees)) + CX;
  y = length * sin(deg2rad(degrees)) + CY;
}

// Angles are shifted by -15 minutes / -3 hours so 0 points at 12 o'clock.
static void drawHands(byte hours, byte minutes, byte seconds,
                      uint16_t secColor, uint16_t minColor, uint16_t hourColor, uint16_t hourTipColor)
{
  int x, y;

  handEnd(SECOND_HAND, (seconds - 15) * 6, x, y);
  display.drawLine(CX, CY, x, y, secColor);

  handEnd(MINUTE_HAND, (minutes - 15) * 6 + seconds / 10, x, y);
  display.drawLine(CX, CY, x, y, minColor);

  handEnd(HOUR_HAND, (hours - 3) * 30 + minutes / 2, x, y);
  display.drawLine(CX, CY, x, y, hourColor);
  display.drawCircle(x, y, 2, hourTipColor);
}

void AnalogClockPattern::start()
{
  // Take over the whole screen, including where the digits were.
  clockMask.clear();
  effects.ClearFrame();
  effects.ShowFrameComplete();
  needsDraw_ = true;
}

void AnalogClockPattern::draw()
{
  // The hands only move once a second, so only redraw then. (This used to
  // redraw every frame and then delay(100), which stalled the whole loop.)
  byte hours = localTime.hour();
  byte minutes = localTime.minute();
  byte seconds = localTime.second();
  if (!needsDraw_ && seconds == previousSecond_)
    return;
  needsDraw_ = false;

  if (hours > 12)
    hours -= 12;

  display.drawCircle(CX, CY, 31, Colors::CYAN);

  display.setTextColor(Colors::BLUE);
  display.setCursor(27, 4);
  display.print("12");
  display.setCursor(4, 29);
  display.print("9");
  display.setCursor(56, 29);
  display.print("3");
  display.setCursor(30, 54);
  display.print("6");

  // Erase the old hands, then draw the new ones.
  drawHands(previousHour_, previousMinute_, previousSecond_,
            Colors::BLACK, Colors::BLACK, Colors::BLACK, Colors::BLACK);
  drawHands(hours, minutes, seconds,
            Colors::RED, Colors::WHITE, Colors::WHITE, Colors::MAGENTA);

  // Centre boss.
  display.drawCircle(CX, CY, 0, Colors::BLACK);
  display.drawCircle(CX, CY, 1, Colors::BLACK);
  display.drawCircle(CX, CY, 2, Colors::CYAN);
  display.fillRect(31, 31, 3, 3, Colors::GREEN);

  display.showBuffer();

  previousHour_ = hours;
  previousMinute_ = minutes;
  previousSecond_ = seconds;
}

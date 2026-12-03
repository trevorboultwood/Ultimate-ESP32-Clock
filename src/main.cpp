/*******************************************************************
    Ultimate ESP32 Clock

    A Tetris-style clock on a 64x64 HUB75 LED panel, with a different
    animated background pattern every minute.

    Built on:
      - PxMatrix by 2dom:           https://github.com/2dom/PxMatrix
      - WiFi Tetris Clock by Brian Lough:
                                    https://github.com/witnessmenow/WiFi-Tetris-Clock
      - Aurora effects from the PxMatrix examples
      - 64x64 analog clock by gentschi:
                                    https://github.com/gentschi/64x64_analog_clock

    Settings (timezone, 12/24 hour, pins...) are in include/Config.h.
 *******************************************************************/

#include <Arduino.h>

#include "Config.h"
#include "Demo.h"
#include "DigitTheme.h"
#include "Display.h"
#include "Effects.h"
#include "LocalTime.h"
#include "Ota.h"
#include "Renderer.h"
#include "Settings.h"
#include "TetrisClock.h"
#include "WebUi.h"
#include "Weather.h"
#include "WifiSetup.h"
#include "patterns/PatternManager.h"
#include "patterns/Sky.h"

void setup()
{
  Serial.begin(115200);
  settingsLoad(); // brightness, 12/24 hour, timezone, patterns (web dashboard)

  // WiFi has to come first: starting the display before WiFi connects crashes.
  connectWifi();
  otaBegin();
  webBegin();
  displayBegin();
  displaySetBrightness(settings.brightness);
  patterns.setEnabled(settings.enabledPatterns);
  tetrisClock.setTwelveHour(settings.twelveHour);
  tetrisClock.setStyle((ClockStyle)settings.clockStyle);
  digitPainter.setTheme((DigitTheme)settings.digitTheme);
  digitPainter.setColour(CRGB(settings.digitColour));
  skyLocation = {settings.latitude, settings.longitude};
  weatherBegin();

  tetrisClock.showConnecting();
  syncTime(settings.timezone.c_str());

  display.clearDisplay();
  tetrisClock.playIntro(INTRO_TEXT);

  // From here on, patterns are drawn on core 0 (Renderer.cpp). loop() keeps
  // the clock, the network and the dashboard.
  rendererBegin();
}

void loop()
{
  otaHandle();
  webHandle();
  displayConsole();
  // ezTime's housekeeping: re-syncs with NTP every 30 minutes. Without it
  // the clock runs on its own crystal from boot and slowly drifts.
  events();

  // Everything below changes the digits or the patterns, which the drawing
  // task on core 0 also uses, so it's done holding the renderer lock. Only
  // take it when there's something to do, so loop() doesn't wait on a frame
  // being drawn every time round.
  demoTick(); // "Show off" mode asks for its next pattern
  int requested = patterns.takeRequest();
  bool busy = requested >= 0 || tetrisClock.updateDue() || tetrisClock.isAnimating() ||
              tetrisClock.hasNews();
  if (!busy)
  {
    delay(1);
    return;
  }

  RendererLock lock;

  // Once a second: check the time and blink the colon.
  tetrisClock.update(patterns.current().showsColon());

  // "Show" on the dashboard: switch pattern now, with the digits put straight
  // in place (no fall). If the minute changes soon after, keep this pattern
  // and just update the digits, so it gets a fair showing.
  if (requested >= 0)
  {
    tetrisClock.finishNow();
    tetrisClock.quietFor(SHOW_PATTERN_HOLD_MS);
    effects.crossfadeFromCurrent(CROSSFADE_FRAMES);
    patterns.select(requested);
  }

  // Digits redrawn in place: nothing more to do (the drawing task repaints
  // them in the theme every frame), but clear the flag.
  tetrisClock.takeRedrawn();

  // A new minute: the digits fall into place. Pattern drawing pauses
  // meanwhile (the drawing task checks isAnimating()).
  if (tetrisClock.isAnimating())
  {
    tetrisClock.animate();
    return;
  }

  // The animation just finished: switch to the next background pattern.
  if (tetrisClock.takeJustFinished())
  {
    patterns.next();
    effects.fadeIn(FADE_IN_FRAMES);
  }
}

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
#include "Display.h"
#include "LocalTime.h"
#include "Ota.h"
#include "Settings.h"
#include "TetrisClock.h"
#include "WebUi.h"
#include "WifiSetup.h"
#include "patterns/PatternManager.h"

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

  tetrisClock.showConnecting();
  syncTime(settings.timezone.c_str());

  display.clearDisplay();
  tetrisClock.playIntro(INTRO_TEXT);
}

void loop()
{
  otaHandle();
  webHandle();
  displayConsole();

  // Once a second: check the time and blink the colon.
  tetrisClock.update(patterns.current().showsColon());

  // "Show" on the dashboard: switch pattern now, with the digits put straight
  // in place (no fall). If the minute changes soon after, keep this pattern
  // and just update the digits, so it gets a fair showing.
  int requested = patterns.takeRequest();
  if (requested >= 0)
  {
    tetrisClock.finishNow();
    tetrisClock.quietFor(SHOW_PATTERN_HOLD_MS);
    tetrisClock.takeRedrawn(); // outlined below instead
    patterns.select(requested);
    if (patterns.current().outlinesClock())
      tetrisClock.outlineDigits();
  }

  // Digits updated in place (a quiet minute change): outline them again.
  if (tetrisClock.takeRedrawn() && patterns.current().outlinesClock())
    tetrisClock.outlineDigits();

  // A new minute: the digits fall into place before anything else is drawn.
  if (tetrisClock.isAnimating())
  {
    tetrisClock.animate();
    return;
  }

  // The animation just finished: switch to the next background pattern.
  if (tetrisClock.takeJustFinished())
  {
    patterns.next();
    if (patterns.current().outlinesClock())
      tetrisClock.outlineDigits();
  }

  patterns.update();
}

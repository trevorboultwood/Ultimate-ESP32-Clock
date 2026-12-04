#pragma once
// Settings people change from the web dashboard, saved in the ESP32's flash
// (NVS) so they survive restarts. Defaults come from Config.h.

#include <Arduino.h>

struct Settings
{
  uint8_t brightness;
  bool twelveHour;
  String timezone;          // Olson name, e.g. "Europe/London"
  uint32_t enabledPatterns; // bit i = pattern i is in the rotation
  float latitude;           // for the Sky pattern and the weather
  float longitude;
  uint8_t clockStyle;       // ClockStyle: 0 falling blocks, 1 sand
  uint8_t digitTheme;       // DigitTheme
  uint32_t digitColour;     // 0xRRGGBB, for the "Colour" theme
};

extern Settings settings;

// Read the saved settings (or the defaults, on first boot).
void settingsLoad();

// Save the current settings.
void settingsSave();

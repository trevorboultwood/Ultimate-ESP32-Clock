#include "Settings.h"
#include "Config.h"
#include "Display.h"

#include <Preferences.h>

Settings settings;

static const char *NAMESPACE = "clock";

void settingsLoad()
{
  Preferences prefs;
  prefs.begin(NAMESPACE, true); // read-only
  settings.brightness = prefs.getUChar("brightness", 255);
  settings.twelveHour = prefs.getBool("twelveHour", TWELVE_HOUR_FORMAT);
  settings.timezone = prefs.getString("timezone", CLOCK_TIMEZONE);
  settings.enabledPatterns = prefs.getULong("patterns", 0xFFFFFFFF);
  settings.latitude = prefs.getFloat("latitude", CLOCK_LATITUDE);
  settings.longitude = prefs.getFloat("longitude", CLOCK_LONGITUDE);
  prefs.end();
}

void settingsSave()
{
  // Writing flash while the panel refresh interrupt runs crashes the ESP32
  // (see displayPause in Display.h).
  displayPause();

  Preferences prefs;
  prefs.begin(NAMESPACE, false);
  prefs.putUChar("brightness", settings.brightness);
  prefs.putBool("twelveHour", settings.twelveHour);
  prefs.putString("timezone", settings.timezone);
  prefs.putULong("patterns", settings.enabledPatterns);
  prefs.putFloat("latitude", settings.latitude);
  prefs.putFloat("longitude", settings.longitude);
  prefs.end();

  displayResume();
}

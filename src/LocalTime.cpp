#include "LocalTime.h"
#include "Config.h"

Timezone localTime;

void syncTime(const char *timezone)
{
  setDebug(INFO);
  waitForSync();

  Serial.println();
  Serial.println("UTC:                       " + UTC.dateTime());

  // The timezone rules are looked up online. If that fails, fall back to
  // the rules in Config.h rather than silently showing UTC.
  if (!localTime.setLocation(timezone))
  {
    Serial.println(F("Timezone lookup failed, using fallback rules"));
    localTime.setPosix(F(CLOCK_TIMEZONE_FALLBACK));
  }

  Serial.print(F("Time in your set timezone: "));
  Serial.println(localTime.dateTime());
}

bool setTimezone(const char *timezone)
{
  // A failed lookup leaves the current rules in place.
  if (localTime.setLocation(timezone))
  {
    Serial.printf("Timezone now %s: %s\n", timezone, localTime.dateTime().c_str());
    return true;
  }
  Serial.printf("Timezone lookup for %s failed\n", timezone);
  return false;
}

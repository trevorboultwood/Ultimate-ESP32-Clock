#include "LocalTime.h"
#include "Config.h"

Timezone localTime;

void syncTime()
{
  setDebug(INFO);
  waitForSync();

  Serial.println();
  Serial.println("UTC:                       " + UTC.dateTime());

  // The timezone rules are looked up online. If that fails, fall back to
  // the rules in Config.h rather than silently showing UTC.
  if (!localTime.setLocation(F(CLOCK_TIMEZONE)))
  {
    Serial.println(F("Timezone lookup failed, using fallback rules"));
    localTime.setPosix(F(CLOCK_TIMEZONE_FALLBACK));
  }

  Serial.print(F("Time in your set timezone: "));
  Serial.println(localTime.dateTime());
}

#pragma once
// The clock's local time, kept in sync over NTP by ezTime.

// ezTime needs Arduino's time_t and String already defined, or it declares a
// conflicting time_t of its own.
#include <Arduino.h>
#include <ezTime.h>

extern Timezone localTime;

// Block until NTP has synced, then set the local timezone from Config.h.
void syncTime();

#pragma once
// Fetches the current weather for skyLocation from Open-Meteo
// (https://open-meteo.com - free, no API key, CC BY 4.0) into weatherNow,
// every WEATHER_REFRESH_MINUTES, in a background task on core 0.

#include <stdint.h>

// Start the background task. Call once WiFi is connected.
void weatherBegin();

// Fetch again now (e.g. after the location changes).
void weatherRefreshNow();

// Seconds since the last successful update, or -1 if there hasn't been one.
int32_t weatherAgeSeconds();

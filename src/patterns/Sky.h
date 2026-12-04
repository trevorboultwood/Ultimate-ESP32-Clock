#pragma once
// Where the clock is, what the weather's doing, and where the sun and moon
// are - used by the Sky pattern. Shared with the emulator, so no hardware
// or network code here: the firmware's Weather.cpp fills in `weatherNow`
// and Settings fills in `skyLocation`.

#include <stdint.h>
#include <time.h>

struct SkyLocation
{
  float latitude;  // degrees, north positive
  float longitude; // degrees, east positive
};

// Current conditions, from Open-Meteo (https://open-meteo.com, CC BY 4.0).
struct WeatherNow
{
  bool valid = false;
  uint8_t code = 0;        // WMO weather code (0 clear ... 95-99 thunderstorm)
  uint8_t cloudCover = 0;  // percent
  float temperatureC = 0;
  float windKmh = 0;
  float precipitationMm = 0;
};

extern SkyLocation skyLocation;
extern WeatherNow weatherNow;

// What the weather code means for drawing.
enum class Precipitation
{
  None,
  Rain,
  Snow,
};
Precipitation precipitationFor(uint8_t code);
bool isFog(uint8_t code);
bool isThunder(uint8_t code);
const char *weatherDescription(uint8_t code);

// Position in the sky, degrees. Azimuth from north, clockwise.
struct SkyPosition
{
  float elevation;
  float azimuth;
};

SkyPosition sunPosition(time_t utc, const SkyLocation &where);
SkyPosition moonPosition(time_t utc, const SkyLocation &where);

// 0 = new moon, 0.25 = first quarter, 0.5 = full, 0.75 = last quarter.
float moonPhase(time_t utc);

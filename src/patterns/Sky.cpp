#include "Sky.h"
#include <math.h>

SkyLocation skyLocation = {51.5f, -0.13f}; // London until set
WeatherNow weatherNow;

// ---- Weather codes (WMO, as used by Open-Meteo) ------------------------------

Precipitation precipitationFor(uint8_t code)
{
  if ((code >= 71 && code <= 77) || code == 85 || code == 86)
    return Precipitation::Snow;
  if ((code >= 51 && code <= 67) || (code >= 80 && code <= 82) || code >= 95)
    return Precipitation::Rain;
  return Precipitation::None;
}

bool isFog(uint8_t code) { return code == 45 || code == 48; }
bool isThunder(uint8_t code) { return code >= 95; }

const char *weatherDescription(uint8_t code)
{
  if (code == 0) return "Clear";
  if (code <= 2) return "Partly cloudy";
  if (code == 3) return "Overcast";
  if (code <= 48) return "Fog";
  if (code <= 57) return "Drizzle";
  if (code <= 67) return "Rain";
  if (code <= 77) return "Snow";
  if (code <= 82) return "Showers";
  if (code <= 86) return "Snow showers";
  return "Thunderstorm";
}

// ---- Sun and moon --------------------------------------------------------------
// A low-precision solar position (good to about a degree, far finer than a
// 64x64 panel needs), from the Astronomical Almanac's approximation.

static constexpr double DEG = M_PI / 180.0;

static double wrap360(double a)
{
  a = fmod(a, 360.0);
  return a < 0 ? a + 360.0 : a;
}

// Days since 2000-01-01 12:00 UTC (J2000).
static double daysSinceJ2000(time_t utc)
{
  return utc / 86400.0 + 2440587.5 - 2451545.0;
}

// Elevation/azimuth of something at ecliptic longitude `lambda` (degrees,
// on the ecliptic) at time n (days since J2000).
static SkyPosition fromEcliptic(double lambda, double n, const SkyLocation &where)
{
  double epsilon = (23.439 - 0.0000004 * n) * DEG; // tilt of Earth's axis
  double l = lambda * DEG;
  double ra = atan2(cos(epsilon) * sin(l), cos(l));
  double dec = asin(sin(epsilon) * sin(l));

  double gmst = wrap360(280.46061837 + 360.98564736629 * n); // sidereal time
  double hourAngle = (gmst + where.longitude) * DEG - ra;
  double lat = where.latitude * DEG;

  double elevation = asin(sin(lat) * sin(dec) + cos(lat) * cos(dec) * cos(hourAngle));
  double azimuth = atan2(-sin(hourAngle), tan(dec) * cos(lat) - sin(lat) * cos(hourAngle));
  return {(float)(elevation / DEG), (float)wrap360(azimuth / DEG)};
}

static double sunEclipticLongitude(double n)
{
  double meanLongitude = wrap360(280.460 + 0.9856474 * n);
  double meanAnomaly = wrap360(357.528 + 0.9856003 * n) * DEG;
  return meanLongitude + 1.915 * sin(meanAnomaly) + 0.020 * sin(2 * meanAnomaly);
}

SkyPosition sunPosition(time_t utc, const SkyLocation &where)
{
  double n = daysSinceJ2000(utc);
  return fromEcliptic(sunEclipticLongitude(n), n, where);
}

float moonPhase(time_t utc)
{
  // Days since a known new moon (2000-01-06 18:14 UTC), in lunar months.
  double days = utc / 86400.0 + 2440587.5 - 2451550.26;
  double phase = fmod(days / 29.530588853, 1.0);
  return (float)(phase < 0 ? phase + 1 : phase);
}

SkyPosition moonPosition(time_t utc, const SkyLocation &where)
{
  // The moon runs ahead of the sun along the ecliptic by its phase: new moon
  // beside the sun, full moon opposite. Ignores the moon's 5 degree tilt,
  // which is a pixel or two at most here.
  double n = daysSinceJ2000(utc);
  return fromEcliptic(sunEclipticLongitude(n) + moonPhase(utc) * 360.0, n, where);
}

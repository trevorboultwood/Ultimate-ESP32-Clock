// The real sky where the clock is: the colours follow the sun through day,
// golden hour, twilight and night; the sun and moon move along their real
// arcs (looking towards the equator: east on the left in the northern
// hemisphere), the moon shows its real phase, stars come out at night, and
// the current weather adds clouds, rain, snow, fog or lightning.

#include "Patterns.h"
#include "Effects.h"
#include "LocalTime.h"
#include "Sky.h"

#include <math.h>

static constexpr int HORIZON = 57; // sky above, ground (with hills) below

// Sky colour at the top and at the horizon, for a given sun elevation.
struct SkyKey
{
  float elevation;
  CRGB top, horizon;
};
static const SkyKey SKY_KEYS[] = {
    {-18, CRGB(0, 0, 6), CRGB(2, 4, 14)},          // night
    {-10, CRGB(2, 3, 22), CRGB(22, 16, 48)},       // nautical twilight
    {-4, CRGB(10, 15, 60), CRGB(150, 60, 50)},     // civil twilight
    {0, CRGB(25, 45, 110), CRGB(255, 115, 45)},    // sunrise / sunset
    {8, CRGB(30, 65, 140), CRGB(230, 160, 95)},    // golden hour
    {20, CRGB(18, 60, 150), CRGB(95, 145, 195)},   // day
    {90, CRGB(15, 55, 160), CRGB(90, 140, 200)},
};

static CRGB lerp(const CRGB &a, const CRGB &b, float t)
{
  t = t < 0 ? 0 : (t > 1 ? 1 : t);
  return CRGB(a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t);
}

static void skyColours(float sunElevation, CRGB &top, CRGB &horizon)
{
  const int n = sizeof(SKY_KEYS) / sizeof(SKY_KEYS[0]);
  if (sunElevation <= SKY_KEYS[0].elevation)
  {
    top = SKY_KEYS[0].top;
    horizon = SKY_KEYS[0].horizon;
    return;
  }
  for (int i = 1; i < n; i++)
  {
    if (sunElevation <= SKY_KEYS[i].elevation)
    {
      float t = (sunElevation - SKY_KEYS[i - 1].elevation) / (SKY_KEYS[i].elevation - SKY_KEYS[i - 1].elevation);
      top = lerp(SKY_KEYS[i - 1].top, SKY_KEYS[i].top, t);
      horizon = lerp(SKY_KEYS[i - 1].horizon, SKY_KEYS[i].horizon, t);
      return;
    }
  }
  top = SKY_KEYS[n - 1].top;
  horizon = SKY_KEYS[n - 1].horizon;
}

// Where something at this elevation/azimuth sits on the panel. Returns false
// if it's below the horizon or behind us.
static bool toPanel(const SkyPosition &p, float &x, float &y)
{
  // Look towards the equator: due south in the north, due north in the south.
  float relative = skyLocation.latitude >= 0 ? p.azimuth - 180 : p.azimuth;
  while (relative > 180)
    relative -= 360;
  while (relative < -180)
    relative += 360;
  if (skyLocation.latitude < 0)
    relative = -relative; // facing north, east is on the right

  x = 32 + relative / 90 * 32;
  y = HORIZON - 1 - p.elevation / 65 * (HORIZON - 6);
  return p.elevation > -3 && x > -6 && x < MATRIX_WIDTH + 6;
}

static int hillTop(int x)
{
  return HORIZON - (int)(2 + 1.5f * (sinf(x * 0.17f) + sinf(x * 0.05f + 2)));
}

void SkyPattern::start()
{
  // Fixed star positions, so the sky looks the same each time it comes round.
  uint32_t seed = 12345;
  for (Star &s : stars_)
  {
    seed = seed * 1103515245 + 12345;
    s.x = (seed >> 16) % MATRIX_WIDTH;
    seed = seed * 1103515245 + 12345;
    s.y = (seed >> 16) % (HORIZON - 6);
    seed = seed * 1103515245 + 12345;
    s.phase = seed >> 24;
  }
  for (Particle &p : particles_)
  {
    p.x = random(MATRIX_WIDTH);
    p.y = random(MATRIX_HEIGHT);
    p.speed = 0;
  }
  lastSkyUpdateMs_ = millis() - 2000; // work out the sky straight away
  flash_ = 0;
}

void SkyPattern::updateSky()
{
  time_t now = UTC.now();
  sun_ = sunPosition(now, skyLocation);
  moon_ = moonPosition(now, skyLocation);
  phase_ = moonPhase(now);
}

void SkyPattern::draw()
{
  frame_++;
  if (millis() - lastSkyUpdateMs_ >= 1000) // the sky moves slowly
  {
    lastSkyUpdateMs_ = millis();
    updateSky();
  }

  const WeatherNow weather = weatherNow;
  const float cover = weather.valid ? weather.cloudCover / 100.0f : 0;
  const float wind = weather.valid ? weather.windKmh : 8;
  const Precipitation precipitation = weather.valid ? precipitationFor(weather.code) : Precipitation::None;
  const float daylight = constrain((sun_.elevation + 8) / 16, 0.0f, 1.0f); // 0 night .. 1 day

  // How dark the clouds are: rain and storm clouds are heavy and grey.
  float shade = 0.9f;
  if (weather.valid)
  {
    if (isThunder(weather.code) || precipitation == Precipitation::Rain)
      shade = weather.code >= 61 ? 0.4f : 0.55f; // rain / drizzle
    else if (precipitation == Precipitation::Snow)
      shade = 0.6f;
    else if (weather.code == 3 || isFog(weather.code))
      shade = 0.65f; // overcast
  }

  CRGB top, horizon;
  skyColours(sun_.elevation, top, horizon);
  // Overcast skies go grey.
  CRGB grey(shade * (daylight * 110 + 8), shade * (daylight * 112 + 8), shade * (daylight * 120 + 10));
  top = lerp(top, grey, cover * 0.8f);
  horizon = lerp(horizon, grey, cover * 0.8f);

  float sunX, sunY;
  bool sunVisible = toPanel(sun_, sunX, sunY);
  float moonX, moonY;
  bool moonVisible = toPanel(moon_, moonX, moonY);

  // ---- Sky gradient, with a glow on the sun's side around sunrise/sunset ----
  float glowStrength = (sun_.elevation > -8 && sun_.elevation < 10) ? 1 - fabsf(sun_.elevation - 1) / 9 : 0;
  glowStrength *= 1 - cover;
  float glowX = sunVisible ? sunX : (sun_.azimuth < 180 ? 0 : MATRIX_WIDTH - 1);
  for (int y = 0; y < HORIZON; y++)
  {
    float t = (float)y / (HORIZON - 1);
    CRGB row = lerp(top, horizon, t * t);
    for (int x = 0; x < MATRIX_WIDTH; x++)
    {
      CRGB c = row;
      if (glowStrength > 0)
      {
        float g = (1 - fabsf(x - glowX) / 45) * glowStrength * t;
        if (g > 0)
          c += CRGB(120 * g, 50 * g, 10 * g);
      }
      effects.leds[XY(x, y)] = c;
    }
  }

  // ---- Stars ----------------------------------------------------------------
  float starAlpha = constrain((-4 - sun_.elevation) / 10, 0.0f, 1.0f) * (1 - cover);
  if (starAlpha > 0)
    for (const Star &s : stars_)
    {
      uint8_t twinkle = 140 + sin8(frame_ * 3 + s.phase) / 3;
      uint8_t b = twinkle * starAlpha;
      effects.leds[XY(s.x, s.y)] += CRGB(b, b, b * 9 / 10);
    }

  // ---- Moon, with its phase -------------------------------------------------
  if (moonVisible)
  {
    const int r = 4;
    float angle = phase_ * 2 * PI;
    uint8_t brightness = 230 - daylight * 110; // pale in daylight
    for (int dy = -r; dy <= r; dy++)
      for (int dx = -r; dx <= r; dx++)
      {
        if (dx * dx + dy * dy > r * r + 1)
          continue;
        int x = (int)moonX + dx, y = (int)moonY + dy;
        if (x < 0 || x >= MATRIX_WIDTH || y < 0 || y >= HORIZON)
          continue;
        // How far across the disc this pixel is (-1 left .. 1 right) for its row.
        float half = sqrtf((float)(r * r + 1 - dy * dy));
        float u = dx / half;
        // Waxing: lit from the right; waning: from the left (northern view).
        bool lit = phase_ < 0.5f ? u > cosf(angle) : u < cosf(angle - PI);
        if (skyLocation.latitude < 0)
          lit = phase_ < 0.5f ? -u > cosf(angle) : -u < cosf(angle - PI);
        effects.leds[XY(x, y)] = lit ? CRGB(brightness, brightness, brightness * 9 / 10)
                                     : effects.leds[XY(x, y)] + CRGB(8, 8, 12); // earthshine
      }
  }

  // ---- Sun, with a soft glow --------------------------------------------------
  if (sunVisible)
  {
    for (int dy = -6; dy <= 6; dy++)
      for (int dx = -6; dx <= 6; dx++)
      {
        int x = (int)sunX + dx, y = (int)sunY + dy;
        if (x < 0 || x >= MATRIX_WIDTH || y < 0 || y >= HORIZON)
          continue;
        float d = sqrtf(dx * dx + dy * dy);
        CRGB &led = effects.leds[XY(x, y)];
        if (d <= 2.6f)
          led = sun_.elevation < 6 ? CRGB(255, 170, 70) : CRGB(255, 245, 200);
        else if (d < 6)
        {
          uint8_t g = (6 - d) / 3.4f * 90 * (1 - cover);
          led += CRGB(g, g * 3 / 4, g / 3);
        }
      }
  }

  // ---- Clouds: drifting noise, as much of the sky as the cloud cover ---------
  if (cover > 0.02f)
  {
    cloudDrift_ += 0.15f + wind / 60;
    uint8_t threshold = 255 - cover * 200;
    CRGB lit = lerp(CRGB(35, 35, 45), sun_.elevation < 8 && sun_.elevation > -4 ? CRGB(255, 160, 130)
                                                                                     : CRGB(200, 205, 215),
                    daylight);
    lit.nscale8(shade * 255);
    for (int y = 0; y < HORIZON; y++)
      for (int x = 0; x < MATRIX_WIDTH; x++)
      {
        uint8_t n = inoise8(x * 18 + (uint16_t)cloudDrift_, y * 34, frame_ / 2);
        if (n <= threshold)
          continue;
        uint8_t density = min((n - threshold) * 4, 255);
        effects.leds[XY(x, y)] = lerp(effects.leds[XY(x, y)], lit, density / 255.0f * 0.9f);
      }
  }

  // ---- Ground: hills, white after snow ------------------------------------------
  CRGB ground = precipitation == Precipitation::Snow ? CRGB(150, 155, 165) : CRGB(18, 42, 16);
  ground = lerp(CRGB(3, 6, 4), ground, daylight);
  for (int x = 0; x < MATRIX_WIDTH; x++)
    for (int y = hillTop(x); y < MATRIX_HEIGHT; y++)
      effects.leds[XY(x, y)] = ground;

  // ---- Rain or snow -----------------------------------------------------------
  if (precipitation != Precipitation::None)
  {
    bool snow = precipitation == Precipitation::Snow;
    float slant = wind / 40;
    for (Particle &p : particles_)
    {
      if (p.speed == 0)
        p.speed = snow ? 0.25f + random(40) / 100.0f : 1.4f + random(80) / 100.0f;
      p.y += p.speed;
      p.x += snow ? slant * 0.5f + sinf((frame_ + p.speed * 100) * 0.1f) * 0.2f : slant;
      if (p.y >= MATRIX_HEIGHT || p.x < 0 || p.x >= MATRIX_WIDTH)
      {
        p.y = -random(10);
        p.x = random(MATRIX_WIDTH);
      }
      if (p.y < 0)
        continue;
      CRGB c = snow ? CRGB(220, 220, 230) : CRGB(90, 110, 170);
      effects.leds[XY((int)p.x, (int)p.y)] = c;
      if (!snow && p.y >= 1)
        effects.leds[XY((int)(p.x - slant), (int)p.y - 1)] += CRGB(30, 40, 70); // streak
    }
  }

  // ---- Fog and lightning -----------------------------------------------------
  if (weather.valid && isFog(weather.code))
    for (int i = 0; i < NUM_LEDS; i++)
      effects.leds[i] = lerp(effects.leds[i], CRGB(daylight * 75 + 10, daylight * 75 + 10, daylight * 80 + 12), 0.4f);

  if (weather.valid && isThunder(weather.code) && random8() < 2)
    flash_ = 255;
  if (flash_)
  {
    for (int i = 0; i < NUM_LEDS; i++)
      effects.leds[i] += CRGB(flash_, flash_, flash_);
    flash_ = flash_ > 40 ? flash_ - 40 : 0;
  }

  effects.ShowFrame();
}

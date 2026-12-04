#include "Weather.h"
#include "Config.h"
#include "patterns/Sky.h"

#include <WiFi.h>

static TaskHandle_t task = nullptr;
static volatile uint32_t lastSuccessMs = 0;
static volatile bool haveWeather = false;

// The value after "key": in Open-Meteo's "current" block.
static bool readNumber(const String &current, const char *key, float &out)
{
  String pattern = String("\"") + key + "\":";
  int at = current.indexOf(pattern);
  if (at < 0)
    return false;
  out = current.substring(at + pattern.length()).toFloat();
  return true;
}

static bool fetch()
{
  if (WiFi.status() != WL_CONNECTED)
    return false;

  // A plain HTTP/1.0 request on a bare connection. (The HTTPClient library
  // would do, but it pulls in the whole HTTPS stack - ~200 KB of flash - for
  // a request that doesn't use it. HTTP/1.0 also means no chunked replies.)
  WiFiClient client;
  client.setTimeout(10);
  if (!client.connect("api.open-meteo.com", 80))
  {
    Serial.println("Weather: can't connect");
    return false;
  }
  client.print(String("GET /v1/forecast?latitude=") + String(skyLocation.latitude, 3) +
               "&longitude=" + String(skyLocation.longitude, 3) +
               "&current=temperature_2m,weather_code,cloud_cover,wind_speed_10m,precipitation"
               " HTTP/1.0\r\nHost: api.open-meteo.com\r\nConnection: close\r\n\r\n");

  // Wait for the reply by sleeping, not spinning: Stream's read functions
  // busy-wait, and this task is on core 0 next to its idle task, whose
  // watchdog resets the chip if it doesn't get to run for 5 seconds.
  uint32_t waitStart = millis();
  while (!client.available() && client.connected() && millis() - waitStart < 10000)
    delay(20);
  if (!client.available())
  {
    Serial.println("Weather: no reply");
    client.stop();
    return false;
  }

  String statusLine = client.readStringUntil('\n');
  if (statusLine.indexOf(" 200 ") < 0)
  {
    Serial.printf("Weather: %s\n", statusLine.c_str());
    client.stop();
    return false;
  }
  String body;
  body.reserve(1024);
  char chunk[128];
  uint32_t start = millis();
  while ((client.connected() || client.available()) && millis() - start < 10000)
  {
    int n = client.available() ? client.read((uint8_t *)chunk, sizeof(chunk)) : 0;
    if (n > 0)
      body.concat(chunk, n);
    else
      delay(10);
  }
  client.stop();

  // Only look inside "current":{...}, not "current_units".
  int at = body.indexOf("\"current\":{");
  if (at < 0)
  {
    Serial.println("Weather: unexpected reply");
    return false;
  }
  String current = body.substring(at);

  float code, cover, temperature, wind, precipitation;
  if (!readNumber(current, "weather_code", code) || !readNumber(current, "cloud_cover", cover) ||
      !readNumber(current, "temperature_2m", temperature) || !readNumber(current, "wind_speed_10m", wind) ||
      !readNumber(current, "precipitation", precipitation))
  {
    Serial.println("Weather: missing fields");
    return false;
  }

  WeatherNow w;
  w.valid = true;
  w.code = (uint8_t)code;
  w.cloudCover = (uint8_t)constrain(cover, 0.0f, 100.0f);
  w.temperatureC = temperature;
  w.windKmh = wind;
  w.precipitationMm = precipitation;
  weatherNow = w;

  Serial.printf("Weather: %s, %.1f C, cloud %u%%, wind %.0f km/h\n", weatherDescription(w.code), w.temperatureC,
                w.cloudCover, w.windKmh);
  return true;
}

static void weatherTask(void *)
{
  vTaskDelay(pdMS_TO_TICKS(5000)); // let the clock finish starting up
  for (;;)
  {
    bool ok = fetch();
    if (ok)
    {
      lastSuccessMs = millis();
      haveWeather = true;
    }
    // Wait for the next refresh - sooner after a failure - or until
    // weatherRefreshNow() wakes us.
    uint32_t waitMs = ok ? WEATHER_REFRESH_MINUTES * 60000UL : 120000UL;
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(waitMs));
  }
}

void weatherBegin()
{
  // Core 0 beside the network stack; low priority, it's never urgent.
  xTaskCreatePinnedToCore(weatherTask, "weather", 8192, nullptr, 1, &task, 0);
}

void weatherRefreshNow()
{
  if (task)
    xTaskNotifyGive(task);
}

int32_t weatherAgeSeconds()
{
  return haveWeather ? (int32_t)((millis() - lastSuccessMs) / 1000) : -1;
}

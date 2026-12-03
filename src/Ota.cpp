#include "Ota.h"
#include "Config.h"
#include "Display.h"
#include "Renderer.h"

#include <ArduinoOTA.h>

void otaBegin()
{
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  if (OTA_PASSWORD[0] != '\0')
    ArduinoOTA.setPassword(OTA_PASSWORD);

  ArduinoOTA.onStart([]() {
    Serial.println("OTA: update starting");
    // The panel refresh keeps one core busy most of the time and can't run
    // while flash is being written, so stop it. The panel goes dark until
    // the clock restarts with the new firmware. Pattern drawing stops too,
    // leaving core 0 to the network.
    rendererStop();
    displayStop();
  });

  ArduinoOTA.onProgress([](unsigned int done, unsigned int total) {
    static int lastPercent = -1;
    int percent = done * 100 / total;
    if (percent / 10 != lastPercent / 10)
      Serial.printf("OTA: %d%%\n", percent);
    lastPercent = percent;
  });

  ArduinoOTA.onEnd([]() {
    Serial.println("OTA: done, restarting");
  });

  ArduinoOTA.onError([](ota_error_t error) {
    Serial.printf("OTA: failed (error %u), restarting\n", error);
    // The refresh was stopped in onStart; a restart brings everything back.
    delay(500);
    ESP.restart();
  });

  ArduinoOTA.begin();
  Serial.printf("OTA: ready as %s.local\n", OTA_HOSTNAME);
}

void otaHandle()
{
  ArduinoOTA.handle();
}

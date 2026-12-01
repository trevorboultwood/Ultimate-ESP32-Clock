#include "WifiSetup.h"
#include "Config.h"
#include <WiFi.h>
#include <WiFiManager.h>

void connectWifi()
{
  WiFiManager wifiManager;
  if (!wifiManager.autoConnect(WIFI_SETUP_AP_NAME, WIFI_SETUP_AP_PASSWORD))
  {
    Serial.println("Failed to connect and hit timeout, restarting");
    ESP.restart();
  }

  Serial.print("WiFi connected to ");
  Serial.println(WiFi.SSID());
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());
}

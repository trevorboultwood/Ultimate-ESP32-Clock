#pragma once

// Join the saved WiFi network. If there isn't one (or it can't be reached),
// WiFiManager opens a setup access point (see Config.h) so the network can
// be chosen from a phone. Restarts the ESP32 if setup times out.
void connectWifi();

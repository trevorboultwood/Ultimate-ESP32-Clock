#pragma once
// The web dashboard: http://<clock IP>/ or http://ultimate-clock.local/
//
// Shows the clock's status, changes the settings in Settings.h (saved on
// the clock), shows a chosen pattern now, and uploads new firmware from a
// browser. If OTA_PASSWORD is set in Config.h, changes need it (user "admin").

// Call once WiFi is connected and the settings are loaded.
void webBegin();

// Call every loop().
void webHandle();

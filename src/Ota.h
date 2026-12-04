#pragma once
// Over-the-air firmware updates: lets PlatformIO flash the clock over WiFi
// (pio run -e ota -t upload) instead of needing the USB cable.

// Call once WiFi is connected.
void otaBegin();

// Call every loop(). Handles an update if one arrives; the clock restarts
// itself when the update finishes.
void otaHandle();

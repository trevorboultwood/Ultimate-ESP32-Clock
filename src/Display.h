#pragma once
// The LED panel itself: the PxMATRIX driver object and the timer interrupt
// that keeps refreshing it.

#include <PxMatrix.h>

extern PxMATRIX display;

// Initialise the panel and start the refresh interrupt.
// Call this only after WiFi is connected - starting it earlier crashes.
void displayBegin();

// Stop refreshing the panel and switch the LEDs off (used during OTA
// updates). Only a restart starts it again.
void displayStop();

// Call every loop(): reads panel-tuning commands from the serial monitor and
// prints refresh timing every 5 seconds. Type "help" to list the commands.
void displayConsole();

// Standard RGB565 colours.
namespace Colors
{
  constexpr uint16_t RED = 0xF800;
  constexpr uint16_t GREEN = 0x07E0;
  constexpr uint16_t BLUE = 0x001F;
  constexpr uint16_t WHITE = 0xFFFF;
  constexpr uint16_t YELLOW = 0xFFE0;
  constexpr uint16_t CYAN = 0x07FF;
  constexpr uint16_t MAGENTA = 0xF81F;
  constexpr uint16_t BLACK = 0x0000;
}

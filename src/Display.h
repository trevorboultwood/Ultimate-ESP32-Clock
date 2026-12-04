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

// Pause / resume the refresh around anything that writes to flash (e.g.
// saving settings). The refresh interrupt's SPI write takes a lock, and if
// it fires while a flash write has suspended the scheduler, the ESP32
// asserts (xQueueSemaphoreTake) and reboots. The panel blinks off briefly.
void displayPause();
void displayResume();

// Call every loop(): reads panel-tuning commands from the serial monitor and
// prints refresh timing every 5 seconds. Type "help" to list the commands.
void displayConsole();

// Panel refresh timing, as last reported by displayConsole() (every 5 s).
struct DisplayStats
{
  uint32_t refreshPerSec = 0; // refresh interrupts per second
  uint32_t avgUs = 0;         // average time per refresh
  uint32_t maxUs = 0;         // slowest refresh
  uint32_t cpuPercent = 0;    // share of one core spent refreshing
  uint32_t imagesPerSec = 0;  // full images (all colour bits) per second
};
DisplayStats displayStats();

// 0-255. Lower values shorten every LED's on-time, so very low settings
// lose the dimmest colours.
void displaySetBrightness(uint8_t brightness);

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

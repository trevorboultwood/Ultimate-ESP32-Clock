#include "Display.h"
#include "Config.h"

PxMATRIX display(MATRIX_WIDTH, MATRIX_HEIGHT, PIN_LAT, PIN_OE, PIN_A, PIN_B, PIN_C, PIN_D, PIN_E);

static hw_timer_t *refreshTimer = nullptr;
static portMUX_TYPE refreshMux = portMUX_INITIALIZER_UNLOCKED;

// Runs every DISPLAY_REFRESH_US to scan out the next part of the image.
static void IRAM_ATTR displayUpdater()
{
  portENTER_CRITICAL_ISR(&refreshMux);
  display.display(DISPLAY_SHOW_TIME);
  portEXIT_CRITICAL_ISR(&refreshMux);
}

void displayBegin()
{
  // display.begin(16, SPI_BUS_CLK, 27, SPI_BUS_MISO, SPI_BUS_SS); // TinyPICO
  display.setMuxDelay(0, 1, 0, 0, 0);
  display.begin(DISPLAY_ROW_PATTERN); // Generic ESP32 including Huzzah
  display.flushDisplay();

  // Hardware timer 0, prescaler 80 -> 1 tick per microsecond.
  refreshTimer = timerBegin(0, 80, true);
  timerAttachInterrupt(refreshTimer, &displayUpdater, true);
  timerAlarmWrite(refreshTimer, DISPLAY_REFRESH_US, true);
  timerAlarmEnable(refreshTimer);

  display.clearDisplay();
}

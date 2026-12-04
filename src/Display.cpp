#include "Display.h"
#include "Config.h"

PxMATRIX display(MATRIX_WIDTH, MATRIX_HEIGHT, PIN_LAT, PIN_OE, PIN_A, PIN_B, PIN_C, PIN_D, PIN_E);

static hw_timer_t *refreshTimer = nullptr;
static portMUX_TYPE refreshMux = portMUX_INITIALIZER_UNLOCKED;

// Settings the tuning console can change while running (see displayConsole).
static volatile uint16_t showTime = DISPLAY_SHOW_TIME;
static uint32_t refreshUs = DISPLAY_REFRESH_US;

// Refresh timing, measured inside the interrupt.
static volatile uint32_t isrCount = 0;
static volatile uint32_t isrTotalUs = 0;
static volatile uint32_t isrMaxUs = 0;

// Runs every refreshUs to scan out the next colour bit-plane of the image.
static void IRAM_ATTR displayUpdater()
{
  portENTER_CRITICAL_ISR(&refreshMux);
  uint32_t start = micros();
  display.display(showTime);
  uint32_t took = micros() - start;
  isrCount++;
  isrTotalUs += took;
  if (took > isrMaxUs)
    isrMaxUs = took;
  portEXIT_CRITICAL_ISR(&refreshMux);
}

void displayBegin()
{
  // display.begin(16, SPI_BUS_CLK, 27, SPI_BUS_MISO, SPI_BUS_SS); // TinyPICO
  display.setMuxDelay(DISPLAY_MUX_DELAY);
  display.begin(DISPLAY_ROW_PATTERN); // Generic ESP32 including Huzzah
  display.flushDisplay();

  // Hardware timer 0, prescaler 80 -> 1 tick per microsecond.
  refreshTimer = timerBegin(0, 80, true);
  timerAttachInterrupt(refreshTimer, &displayUpdater, true);
  timerAlarmWrite(refreshTimer, refreshUs, true);
  timerAlarmEnable(refreshTimer);

  display.clearDisplay();
}

void displayPause()
{
  if (refreshTimer)
    timerAlarmDisable(refreshTimer);
  digitalWrite(PIN_OE, HIGH); // don't leave the last row lit
}

void displayResume()
{
  if (refreshTimer)
    timerAlarmEnable(refreshTimer);
}

void displayStop()
{
  if (refreshTimer)
    timerAlarmDisable(refreshTimer);
  // Make sure the last row isn't left lit (OE high = LEDs off).
  digitalWrite(PIN_OE, HIGH);
}

// ============================================================================
//  Tuning console
//  Type commands into the serial monitor (115200 baud) to try panel settings
//  live. Once something looks right, copy the values into Config.h.
// ============================================================================

// The last 5-second refresh report, for the web dashboard.
static DisplayStats lastStats;

static void printSettings()
{
  Serial.printf("show=%u us  refresh=%u us\n", showTime, refreshUs);
}

static void printStats()
{
  portENTER_CRITICAL(&refreshMux);
  uint32_t count = isrCount, total = isrTotalUs, maxUs = isrMaxUs;
  isrCount = isrTotalUs = isrMaxUs = 0;
  portEXIT_CRITICAL(&refreshMux);

  static uint32_t lastMs = 0;
  uint32_t now = millis();
  uint32_t windowMs = now - lastMs;
  lastMs = now;
  if (count == 0 || windowMs == 0)
    return;

  // Each interrupt sends one colour bit-plane; a full image needs
  // PxMATRIX_COLOR_DEPTH of them.
  lastStats.refreshPerSec = count * 1000UL / windowMs;
  lastStats.avgUs = total / count;
  lastStats.maxUs = maxUs;
  lastStats.cpuPercent = total / 10UL / windowMs;
  lastStats.imagesPerSec = lastStats.refreshPerSec / PxMATRIX_COLOR_DEPTH;

  Serial.printf("refresh: %lu/s, avg %lu us, max %lu us, %lu%% of CPU, %lu full images/s\n",
                (unsigned long)lastStats.refreshPerSec, (unsigned long)lastStats.avgUs,
                (unsigned long)lastStats.maxUs, (unsigned long)lastStats.cpuPercent,
                (unsigned long)lastStats.imagesPerSec);
}

DisplayStats displayStats()
{
  return lastStats;
}

void displaySetBrightness(uint8_t brightness)
{
  display.setBrightness(brightness);
}

static void runCommand(char *line)
{
  char *cmd = strtok(line, " ");
  if (!cmd)
    return;

  auto arg = [](int fallback) {
    char *t = strtok(nullptr, " ");
    return t ? atoi(t) : fallback;
  };

  if (!strcmp(cmd, "show"))
    showTime = arg(showTime);
  else if (!strcmp(cmd, "refresh"))
  {
    refreshUs = max(200, arg(refreshUs));
    timerAlarmWrite(refreshTimer, refreshUs, true);
  }
  else if (!strcmp(cmd, "mux"))
  {
    int a = arg(0), b = arg(0), c = arg(0), d = arg(0), e = arg(0);
    display.setMuxDelay(a, b, c, d, e);
    Serial.printf("mux delays %d %d %d %d %d\n", a, b, c, d, e);
  }
  else if (!strcmp(cmd, "fast"))
  {
    bool on = arg(1);
    display.setFastUpdate(on);
    Serial.printf("fast update %s\n", on ? "on" : "off");
  }
  else if (!strcmp(cmd, "bright"))
  {
    int b = constrain(arg(255), 0, 255);
    display.setBrightness(b);
    Serial.printf("brightness %d\n", b);
  }
  else if (!strcmp(cmd, "stats"))
  {
    printStats();
    return;
  }
  else
  {
    Serial.println(F("commands: show <us> | refresh <us> | mux <a b c d e> | fast <0|1> | bright <0-255> | stats"));
    return;
  }
  printSettings();
}

void displayConsole()
{
  static char line[48];
  static uint8_t len = 0;

  while (Serial.available())
  {
    char c = Serial.read();
    if (c == '\r' || c == '\n')
    {
      if (len)
      {
        line[len] = '\0';
        runCommand(line);
        len = 0;
      }
    }
    else if (len < sizeof(line) - 1)
      line[len++] = c;
  }

  // Timing report every 5 seconds.
  static uint32_t lastReport = 0;
  if (millis() - lastReport >= 5000)
  {
    lastReport = millis();
    printStats();
  }
}

#include "Renderer.h"
#include "Config.h"
#include "DigitTheme.h"
#include "TetrisClock.h"
#include "patterns/PatternManager.h"

#include <Arduino.h>

static SemaphoreHandle_t lock = nullptr;
static volatile bool stopped = false;
static volatile uint32_t lastFps = 0;

static void rendererTask(void *)
{
  TickType_t lastWake = xTaskGetTickCount();
  uint32_t frames = 0;
  uint32_t fpsStart = millis();

  for (;;)
  {
    // A steady PATTERN_FRAME_MS pace that doesn't drift.
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PATTERN_FRAME_MS));

    if (!stopped)
    {
      xSemaphoreTake(lock, portMAX_DELAY);
      // The falling digits own the screen while they animate.
      if (!tetrisClock.isAnimating())
      {
        patterns.drawFrame();
        // The digits in their colour theme (animated themes keep moving),
        // with a dark ring round them over busy patterns.
        digitPainter.paint(patterns.current().needsHalo());
        frames++;
      }
      xSemaphoreGive(lock);
    }

    // A slow frame: don't try to catch up with a burst, and let core 0's
    // idle task run (its watchdog resets the chip if it never gets time).
    TickType_t now = xTaskGetTickCount();
    if (now - lastWake >= pdMS_TO_TICKS(PATTERN_FRAME_MS))
    {
      lastWake = now;
      vTaskDelay(1);
    }

    uint32_t ms = millis();
    if (ms - fpsStart >= 5000)
    {
      lastFps = frames * 1000UL / (ms - fpsStart);
      Serial.printf("patterns: %lu frames/s on core %d (%s)\n",
                    (unsigned long)lastFps, xPortGetCoreID(), patterns.current().name());
      frames = 0;
      fpsStart = ms;
    }
  }
}

void rendererBegin()
{
  lock = xSemaphoreCreateMutex();
  // Priority 1 (like loop()): WiFi's tasks on core 0 are far higher, so the
  // network always comes first. 8 KB stack is plenty for the patterns.
  xTaskCreatePinnedToCore(rendererTask, "patterns", 8192, nullptr, 1, nullptr, 0);
}

void rendererLock()
{
  if (lock)
    xSemaphoreTake(lock, portMAX_DELAY);
}

void rendererUnlock()
{
  if (lock)
    xSemaphoreGive(lock);
}

void rendererStop()
{
  stopped = true;
}

uint32_t rendererFps()
{
  return lastFps;
}

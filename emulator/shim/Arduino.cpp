#include "Arduino.h"

#include <chrono>
#include <random>
#include <thread>

SerialPort Serial;

static const auto startTime = std::chrono::steady_clock::now();

unsigned long millis(void)
{
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::steady_clock::now() - startTime)
      .count();
}

unsigned long micros(void)
{
  return std::chrono::duration_cast<std::chrono::microseconds>(
             std::chrono::steady_clock::now() - startTime)
      .count();
}

unsigned long delay(unsigned long ms)
{
  std::this_thread::sleep_for(std::chrono::milliseconds(ms));
  return ms;
}

static std::mt19937 &rng()
{
  static std::mt19937 engine(std::random_device{}());
  return engine;
}

long random(long max)
{
  return max <= 0 ? 0 : random(0, max);
}

long random(long min, long max)
{
  if (max <= min)
    return min;
  return std::uniform_int_distribution<long>(min, max - 1)(rng());
}

void randomSeed(unsigned long seed)
{
  rng().seed(seed);
}

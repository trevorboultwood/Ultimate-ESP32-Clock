#pragma once
// Just enough of the Arduino API for the clock's pattern code to compile and
// run on a PC. Only what the firmware actually uses is here.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>

#include "Print.h"

// Adafruit_GFX.h mentions these; a std::string is a good enough String.
class __FlashStringHelper;
class String : public std::string
{
public:
  using std::string::string;
  String(const std::string &s) : std::string(s) {}
};

typedef unsigned char byte; // same as FastLED's Linux port
typedef bool boolean;

#ifndef PI
#define PI 3.14159265358979323846
#endif

#define F(text) (text)
#define PROGMEM

template <typename T, typename L, typename H>
inline T constrain(T value, L low, H high)
{
  return value < low ? low : (value > high ? high : value);
}

using std::max;
using std::min;

// Signatures match the declarations in FastLED's Linux port
// (lib/FastLED/platforms/unix/linux/led_sysdefs_linux.h).
unsigned long millis(void);
unsigned long micros(void);
unsigned long delay(unsigned long ms);

// Arduino's random(max) and random(min, max). glibc's random(void) is
// a different overload, so these sit alongside it.
long random(long max);
long random(long min, long max);
void randomSeed(unsigned long seed);

// Serial just goes to the terminal.
class SerialPort
{
public:
  template <typename T>
  void print(const T &value) { std::cout << value; }
  template <typename T>
  void println(const T &value) { std::cout << value << std::endl; }
  void println() { std::cout << std::endl; }
  template <typename... Args>
  void printf(const char *format, Args... args)
  {
    std::printf(format, args...);
    std::fflush(stdout);
  }
};

extern SerialPort Serial;

#pragma once
// Minimal Arduino Print class. Adafruit_GFX derives from it so that
// display.print("12") draws text.

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

class Print
{
public:
  virtual ~Print() = default;

  virtual size_t write(uint8_t c) = 0;

  virtual size_t write(const uint8_t *buffer, size_t size)
  {
    size_t n = 0;
    while (size--)
      n += write(*buffer++);
    return n;
  }

  size_t write(const char *str) { return str ? write((const uint8_t *)str, strlen(str)) : 0; }

  size_t print(const char *str) { return write(str); }
  size_t print(char c) { return write((uint8_t)c); }
  size_t print(long n)
  {
    char buf[24];
    snprintf(buf, sizeof(buf), "%ld", n);
    return write(buf);
  }
  size_t print(int n) { return print((long)n); }
  size_t print(unsigned long n)
  {
    char buf[24];
    snprintf(buf, sizeof(buf), "%lu", n);
    return write(buf);
  }
  size_t print(unsigned int n) { return print((unsigned long)n); }

  size_t println() { return write("\r\n"); }
  template <typename T>
  size_t println(const T &value) { return print(value) + println(); }
};

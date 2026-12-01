#pragma once
// Stand-in for the ezTime library: the PC's own local time.

#include <cstdint>
#include <ctime>

class Timezone
{
public:
  uint8_t hour() const { return now().tm_hour; }
  uint8_t minute() const { return now().tm_min; }
  uint8_t second() const { return now().tm_sec; }

private:
  static std::tm now()
  {
    std::time_t t = std::time(nullptr);
    std::tm local{};
    localtime_r(&t, &local);
    return local;
  }
};

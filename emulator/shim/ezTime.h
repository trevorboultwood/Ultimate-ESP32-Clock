#pragma once
// Stand-in for the ezTime library: the PC's clock, optionally shifted to a
// chosen moment for testing (emulator --time).

#include <cstdint>
#include <ctime>

// Seconds added to the PC's clock (set by the emulator's --time option).
extern long long emulatorTimeOffset;

class Timezone
{
public:
  explicit Timezone(bool utc = false) : utc_(utc) {}

  time_t now() const { return std::time(nullptr) + emulatorTimeOffset; }
  uint8_t hour() const { return parts().tm_hour; }
  uint8_t minute() const { return parts().tm_min; }
  uint8_t second() const { return parts().tm_sec; }

private:
  std::tm parts() const
  {
    time_t t = now();
    std::tm out{};
    if (utc_)
      gmtime_r(&t, &out);
    else
      localtime_r(&t, &out);
    return out;
  }

  bool utc_;
};

extern Timezone UTC;

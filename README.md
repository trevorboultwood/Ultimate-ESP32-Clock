# Ultimate-ESP32-Clock
Combined various pxmatrix related projects into a fabulous clock.

The PxMatrix is a brilliant project which allows us to interface with p2.5 and other displays. More information can be found via https://github.com/2dom/PxMatrix .

The main clock display has been taken from witnessmenow (https://github.com/witnessmenow/WiFi-Tetris-Clock) and have combined this with various effects from the Aurora_Demoaura example from pxmatrix itself. I ave re-implemented the abstraction layer a lot allowing the main loop to be in control of the patterns. Additional patterns have been taken from other projects such as the analog clock from gentschi (https://github.com/gentschi/64x64_analog_clock). I have finally added the wifi manager which allows this to be given to friends and family so they can configure the wifi.

Lastly within the project I have created a case which can house the screen and the esp32 which protects the clock from being damanged. I found that the edge leds are prone to become faulty after a small fall.

## Project layout

```
include/Config.h          All the settings: timezone, 12/24 hour, wiring, timings
src/main.cpp              setup() and loop() - ties everything together
src/Display.*             The PxMATRIX panel and its refresh interrupt
src/WifiSetup.*           WiFiManager connection / setup portal
src/LocalTime.*           NTP time sync and timezone (ezTime)
src/TetrisClock.*         The falling-block clock face
src/ClockMask.*           Remembers which pixels are clock digits
src/MaskedDisplay.*       Records the Tetris digits into ClockMask as they're drawn
src/Effects.*             Off-screen LED buffer + toolbox of drawing effects
src/Palette.*             The shared colour palette
src/MatrixMath.*          XY() and small wave helpers
src/patterns/             One file per background pattern, plus PatternManager
emulator/                 Runs the patterns on a PC, no ESP32 needed (see emulator/README.md)
```

Every minute the time falls into place, then the next background pattern plays around the digits until the minute changes.

### Web dashboard and updates
Once the clock is on WiFi, open `http://<clock IP>/` or `http://ultimate-clock.local/` (the IP is printed over serial at boot). From there you can:
- see the time, current pattern and frame rates
- set brightness, 12/24 hour and timezone (saved on the clock)
- choose which patterns take turns, or show one now
- upload new firmware (`.pio/build/esp-wrover-kit/firmware.bin`)

Or update straight from PlatformIO over WiFi: `pio run -e ota -t upload` (set the clock's IP in `platformio.ini`, `env:ota`). Set `OTA_PASSWORD` in `include/Config.h` to require a password for both.

### Adding a pattern
1. Declare a class deriving from `Pattern` in `src/patterns/Patterns.h`.
2. Implement `draw()` (and optionally `start()`) in a new `.cpp` in `src/patterns/`.
3. Add it to the `playlist` in `src/patterns/PatternManager.cpp`.
4. Try it on your PC before flashing: `wsl ./emulator/run.sh "<pattern name>" --clock`.

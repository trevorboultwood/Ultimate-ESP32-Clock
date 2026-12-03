# Pattern emulator

Runs the clock's background patterns on your PC, in a window that looks like
the 64x64 panel. Use it to try out a new pattern in seconds instead of
building and flashing the ESP32 every time.

It compiles the **same pattern code as the firmware**: `src/patterns/`,
`Effects`, `Palette`, `ClockMask` and `MaskedDisplay`. Nothing is copied, so
whatever you see here is what the clock will draw. Only the hardware is
swapped out, by small stand-ins in [shim/](shim/):

| Firmware uses                 | Emulator uses                                |
|-------------------------------|----------------------------------------------|
| PxMatrix panel driver         | `shim/PxMatrix.*` - a framebuffer shown in an SDL window |
| Arduino core (`millis`, `random`, `Serial`...) | `shim/Arduino.*`            |
| ezTime (NTP time)             | `shim/ezTime.h` - your PC's clock            |
| FastLED                       | `lib/FastLED` - FastLED 3.1's Linux port     |
| Adafruit GFX                  | `lib/Adafruit_GFX` - the same library        |

The Tetris digits aren't emulated; `--clock` draws the time as plain text
instead. It goes through `MaskedDisplay` just like the Tetris library, so
patterns flow around it (and outline it) the same way they do on the clock.

## Running it

It builds and runs in **WSL** (Ubuntu), which shows the window on your
Windows desktop. One-time setup inside WSL:

```sh
sudo apt install g++ cmake libsdl2-dev
```

Then from the project folder, in PowerShell or a WSL terminal:

```sh
wsl ./emulator/run.sh                  # start on the first pattern
wsl ./emulator/run.sh plasma --clock   # a pattern by name, with the time shown
wsl ./emulator/run.sh 7                # ...or by number
wsl ./emulator/run.sh --list           # list the patterns
```

(Drop the `wsl` prefix if you're already in a WSL terminal.)

`run.sh` rebuilds only what changed, so after editing a pattern just run it
again. The build goes into `~/.cache/ultimate-clock-emulator` inside WSL.

### Keys

| Key           | Does                          |
|---------------|-------------------------------|
| Right / Space | Next pattern                  |
| Left          | Previous pattern              |
| P             | Pick a new random palette     |
| C             | Show / hide the clock digits  |
| Esc / Q       | Quit                          |

The window title shows the pattern name and frame rate.

### Options

| Option              | Does                                                   |
|---------------------|--------------------------------------------------------|
| `--clock`           | Start with the time shown                              |
| `--fps N`           | Frame rate (default: the clock's 30, from `Config.h`)  |
| `--scale N`         | Window pixels per LED (default 12)                     |
| `--auto N`          | Move to the next pattern every N seconds               |
| `--screenshot FILE` | Run without a window, save a `.bmp` and exit           |
| `--frames N`        | Frames to run before that screenshot (default 120)     |

## Speed

Some patterns move one step per frame rather than per millisecond (Cube,
Snake, Plasma...), so how fast they look depends on the frame rate. The
clock draws patterns at a steady `PATTERN_FRAME_MS` (30 fps) and the
emulator uses the same pace, so they match - as long as the ESP32 keeps
up. The clock prints `patterns: N frames/s` over serial every 5 seconds; if
a heavy pattern shows fewer than 30 there, it will run slower on the panel
than in the emulator.

## Adding a pattern

Exactly as for the clock (see the main README): add the class to
`src/patterns/Patterns.h`, implement it in a new `.cpp` in `src/patterns/`,
and add it to the playlist in `PatternManager.cpp`. The emulator picks up new
files in `src/patterns/` automatically - just run `run.sh` again.

## Credits

Started life as the separate
[Px-Matrix-Pattern-Emulator](https://github.com/trevorboultwood/Px-Matrix-Pattern-Emulator)
project. Its two patterns are now `PlasmaCaleidoscopePattern` and
`NoisePattern`. FastLED (MIT) and Adafruit GFX (BSD) keep their own licences
in `lib/`.

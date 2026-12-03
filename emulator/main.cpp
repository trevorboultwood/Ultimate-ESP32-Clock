// Ultimate ESP32 Clock - pattern emulator
//
// Runs the clock's real background patterns (src/patterns, Effects, Palette,
// ClockMask) on a PC, drawing the 64x64 panel in a window. See README.md.

#include <SDL.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <strings.h>

#include "ClockMask.h"
#include "Config.h"
#include "DigitTheme.h"
#include "Display.h"
#include "Effects.h"
#include "LocalTime.h"
#include "MaskedDisplay.h"
#include "Palette.h"
#include "patterns/PatternManager.h"
#include "patterns/Sky.h"

// The firmware creates these in Display.cpp / LocalTime.cpp, which need the
// real hardware and network, so the emulator owns them instead.
PxMATRIX display(MATRIX_WIDTH, MATRIX_HEIGHT);
Timezone localTime;
Timezone UTC(true);
long long emulatorTimeOffset = 0;

namespace
{
  struct Options
  {
    const char *pattern = nullptr;
    int fps = 1000 / PATTERN_FRAME_MS; // same pace as the clock
    int scale = 12; // window pixels per LED
    bool showClock = false;
    int autoAdvanceSeconds = 0;
    const char *screenshot = nullptr;
    int frames = 120;
  };

  void printUsage()
  {
    std::printf(
        "Usage: clock-emulator [pattern] [options]\n"
        "\n"
        "  pattern            Name or number of the pattern to start on (see --list)\n"
        "  --list             List the patterns and exit\n"
        "  --clock            Show the time over the pattern, like the real clock\n"
        "  --fps N            Frames per second (default: the clock's, from Config.h)\n"
        "  --scale N          Window pixels per LED (default 12)\n"
        "  --auto N           Move to the next pattern every N seconds\n"
        "  --screenshot FILE  Run without a window, save a .bmp after --frames, exit\n"
        "  --frames N         Frames to run before the screenshot (default 120)\n"
        "  --time WHEN        Pretend it's this UTC time, e.g. \"2026-06-21 20:30\"\n"
        "  --location LAT,LON Where the clock is, for the Sky pattern (default London)\n"
        "  --weather KIND     clear, partly, cloudy, fog, rain, snow or storm\n"
        "  --theme NAME       Digit colours: classic, white, colour, palette, rainbow,\n"
        "                     sunset, fire, ice or shuffle\n"
        "\n"
        "Keys: Right/Space next pattern, Left previous, P new palette,\n"
        "      C toggle clock, Esc/Q quit\n");
  }

  bool parseArgs(int argc, char **argv, Options &opt)
  {
    for (int i = 1; i < argc; i++)
    {
      std::string arg = argv[i];
      auto value = [&](const char *flag) -> const char * {
        if (i + 1 >= argc)
        {
          std::fprintf(stderr, "%s needs a value\n", flag);
          std::exit(2);
        }
        return argv[++i];
      };

      if (arg == "--help" || arg == "-h")
      {
        printUsage();
        std::exit(0);
      }
      else if (arg == "--list")
      {
        for (int p = 0; p < patterns.count(); p++)
          std::printf("%2d  %s\n", p, patterns.at(p).name());
        std::exit(0);
      }
      else if (arg == "--theme")
      {
        std::string want = value("--theme");
        bool found = false;
        for (int t = 0; t < (int)DigitTheme::Count; t++)
          if (strcasecmp(want.c_str(), DigitPainter::name((DigitTheme)t)) == 0)
          {
            digitPainter.setTheme((DigitTheme)t);
            found = true;
          }
        if (!found)
        {
          std::fprintf(stderr, "--theme: classic, white, colour, palette, rainbow, sunset, fire, ice or shuffle\n");
          std::exit(2);
        }
      }
      else if (arg == "--clock")
        opt.showClock = true;
      else if (arg == "--fps")
        opt.fps = std::max(1, std::atoi(value("--fps")));
      else if (arg == "--scale")
        opt.scale = std::max(2, std::atoi(value("--scale")));
      else if (arg == "--auto")
        opt.autoAdvanceSeconds = std::max(0, std::atoi(value("--auto")));
      else if (arg == "--screenshot")
        opt.screenshot = value("--screenshot");
      else if (arg == "--frames")
        opt.frames = std::max(1, std::atoi(value("--frames")));
      else if (arg == "--time")
      {
        const char *when = value("--time");
        std::tm t{};
        if (std::sscanf(when, "%d-%d-%d %d:%d", &t.tm_year, &t.tm_mon, &t.tm_mday, &t.tm_hour, &t.tm_min) != 5)
        {
          std::fprintf(stderr, "--time needs \"YYYY-MM-DD HH:MM\" (UTC)\n");
          std::exit(2);
        }
        t.tm_year -= 1900;
        t.tm_mon -= 1;
        emulatorTimeOffset = (long long)timegm(&t) - (long long)std::time(nullptr);
      }
      else if (arg == "--location")
      {
        if (std::sscanf(value("--location"), "%f,%f", &skyLocation.latitude, &skyLocation.longitude) != 2)
        {
          std::fprintf(stderr, "--location needs LAT,LON, e.g. 51.5,-0.13\n");
          std::exit(2);
        }
      }
      else if (arg == "--weather")
      {
        struct Kind
        {
          const char *name;
          uint8_t code, cover;
        };
        static const Kind kinds[] = {{"clear", 0, 0},  {"partly", 2, 45}, {"cloudy", 3, 100}, {"fog", 45, 100},
                                     {"rain", 63, 95}, {"snow", 73, 95},  {"storm", 95, 100}};
        std::string kind = value("--weather");
        bool found = false;
        for (const Kind &k : kinds)
          if (kind == k.name)
          {
            weatherNow.valid = true;
            weatherNow.code = k.code;
            weatherNow.cloudCover = k.cover;
            weatherNow.windKmh = 15;
            weatherNow.temperatureC = 8;
            found = true;
          }
        if (!found)
        {
          std::fprintf(stderr, "--weather: clear, partly, cloudy, fog, rain, snow or storm\n");
          std::exit(2);
        }
      }
      else if (arg.rfind("--", 0) == 0)
      {
        std::fprintf(stderr, "Unknown option %s\n\n", arg.c_str());
        printUsage();
        return false;
      }
      else
        opt.pattern = argv[i];
    }
    return true;
  }

  int patternIndexFromArg(const char *arg)
  {
    char *end = nullptr;
    long n = std::strtol(arg, &end, 10);
    if (*arg && *end == '\0')
      return (n >= 0 && n < patterns.count()) ? (int)n : -1;
    return patterns.find(arg);
  }

  // ---- The clock digits -----------------------------------------------------
  // The real clock draws Tetris digits; here plain text stands in for them.
  // It goes through MaskedDisplay exactly like the Tetris library does, so
  // the patterns flow around it the same way.

  MaskedDisplay clockGfx(display, clockMask);
  int shownMinute = -1;

  void drawClock()
  {
    char text[8];
    int hour = localTime.hour();
    if (TWELVE_HOUR_FORMAT)
    {
      hour %= 12;
      if (hour == 0)
        hour = 12;
    }
    std::snprintf(text, sizeof(text), "%2d:%02d", hour, localTime.minute());

    clockMask.clear();
    clockGfx.setTextSize(2);
    clockGfx.setTextColor(Colors::WHITE);
    clockGfx.setCursor(2, 25);
    clockGfx.print(text);
    shownMinute = localTime.minute();
  }

  // What the firmware does when the Tetris animation finishes: the screen
  // holds only the digits, then the next pattern starts around them.
  void startPattern(int index, bool showClock)
  {
    display.clearDisplay();
    clockMask.clear();
    if (showClock)
      drawClock();

    patterns.select(index);
  }

  // ---- Window -----------------------------------------------------------------

  struct Window
  {
    SDL_Window *window = nullptr;
    SDL_Renderer *renderer = nullptr;
    SDL_Texture *leds = nullptr; // 64x64, one texel per LED
    SDL_Texture *mask = nullptr; // black with round holes, drawn on top
    int size = 0;
  };

  // A black overlay with a transparent circle over each LED, so the scaled-up
  // pixels look like the round LEDs of the real panel.
  SDL_Texture *makeLedMask(SDL_Renderer *renderer, int scale)
  {
    const int w = MATRIX_WIDTH * scale, h = MATRIX_HEIGHT * scale;
    SDL_Surface *surface = SDL_CreateRGBSurfaceWithFormat(0, w, h, 32, SDL_PIXELFORMAT_ARGB8888);
    if (!surface)
      return nullptr;

    const float radius = scale * 0.42f;
    auto *pixels = static_cast<uint32_t *>(surface->pixels);
    for (int y = 0; y < h; y++)
    {
      for (int x = 0; x < w; x++)
      {
        float dx = (x % scale) + 0.5f - scale / 2.0f;
        float dy = (y % scale) + 0.5f - scale / 2.0f;
        float edge = radius - SDL_sqrtf(dx * dx + dy * dy); // >0 inside the LED
        float alpha = edge >= 1 ? 0 : edge <= 0 ? 255 : 255 * (1 - edge);
        pixels[y * (surface->pitch / 4) + x] = (uint32_t)alpha << 24; // black
      }
    }

    SDL_Texture *texture = SDL_CreateTextureFromSurface(renderer, surface);
    SDL_FreeSurface(surface);
    if (texture)
      SDL_SetTextureBlendMode(texture, SDL_BLENDMODE_BLEND);
    return texture;
  }

  bool openWindow(Window &win, const Options &opt)
  {
    const bool headless = opt.screenshot != nullptr;
    if (headless && !std::getenv("SDL_VIDEODRIVER"))
      setenv("SDL_VIDEODRIVER", "offscreen", 1);

    if (SDL_Init(SDL_INIT_VIDEO) != 0)
    {
      std::fprintf(stderr, "SDL could not start: %s\n", SDL_GetError());
      return false;
    }

    win.size = MATRIX_WIDTH * opt.scale;
    win.window = SDL_CreateWindow("Clock emulator", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                                  win.size, win.size, headless ? SDL_WINDOW_HIDDEN : 0);
    if (!win.window)
    {
      std::fprintf(stderr, "Could not open a window: %s\n", SDL_GetError());
      return false;
    }

    SDL_SetHint(SDL_HINT_RENDER_SCALE_QUALITY, "0"); // keep LEDs crisp
    win.renderer = SDL_CreateRenderer(win.window, -1, headless ? SDL_RENDERER_SOFTWARE : SDL_RENDERER_ACCELERATED);
    if (!win.renderer)
      win.renderer = SDL_CreateRenderer(win.window, -1, SDL_RENDERER_SOFTWARE);
    if (!win.renderer)
    {
      std::fprintf(stderr, "Could not create a renderer: %s\n", SDL_GetError());
      return false;
    }

    win.leds = SDL_CreateTexture(win.renderer, SDL_PIXELFORMAT_RGB888, SDL_TEXTUREACCESS_STREAMING,
                                 MATRIX_WIDTH, MATRIX_HEIGHT);
    win.mask = makeLedMask(win.renderer, opt.scale);
    return win.leds && win.mask;
  }

  void present(Window &win)
  {
    void *texels;
    int pitch;
    if (SDL_LockTexture(win.leds, nullptr, &texels, &pitch) == 0)
    {
      for (int y = 0; y < MATRIX_HEIGHT; y++)
      {
        auto *row = reinterpret_cast<uint32_t *>(static_cast<uint8_t *>(texels) + y * pitch);
        for (int x = 0; x < MATRIX_WIDTH; x++)
          row[x] = display.pixelRGB(x, y);
      }
      SDL_UnlockTexture(win.leds);
    }

    SDL_RenderClear(win.renderer);
    SDL_RenderCopy(win.renderer, win.leds, nullptr, nullptr);
    SDL_RenderCopy(win.renderer, win.mask, nullptr, nullptr);
    SDL_RenderPresent(win.renderer);
  }

  bool saveScreenshot(Window &win, const char *path)
  {
    SDL_Surface *shot = SDL_CreateRGBSurfaceWithFormat(0, win.size, win.size, 32, SDL_PIXELFORMAT_ARGB8888);
    bool ok = shot &&
              SDL_RenderReadPixels(win.renderer, nullptr, SDL_PIXELFORMAT_ARGB8888, shot->pixels, shot->pitch) == 0 &&
              SDL_SaveBMP(shot, path) == 0;
    if (!ok)
      std::fprintf(stderr, "Could not save %s: %s\n", path, SDL_GetError());
    SDL_FreeSurface(shot);
    return ok;
  }

  void closeWindow(Window &win)
  {
    if (win.mask)
      SDL_DestroyTexture(win.mask);
    if (win.leds)
      SDL_DestroyTexture(win.leds);
    if (win.renderer)
      SDL_DestroyRenderer(win.renderer);
    if (win.window)
      SDL_DestroyWindow(win.window);
    SDL_Quit();
  }
}

int main(int argc, char **argv)
{
  Options opt;
  if (!parseArgs(argc, argv, opt))
    return 2;

  int startIndex = 0;
  if (opt.pattern)
  {
    startIndex = patternIndexFromArg(opt.pattern);
    if (startIndex < 0)
    {
      std::fprintf(stderr, "No pattern called \"%s\". Try --list.\n", opt.pattern);
      return 2;
    }
  }

  Window win;
  if (!openWindow(win, opt))
  {
    closeWindow(win);
    return 1;
  }

  bool showClock = opt.showClock;
  startPattern(startIndex, showClock);

  const Uint32 frameMs = 1000 / opt.fps;
  Uint32 lastSwitch = SDL_GetTicks();
  Uint32 fpsStart = SDL_GetTicks();
  int fpsFrames = 0;
  int frame = 0;
  bool running = true;

  while (running)
  {
    const Uint32 frameStart = SDL_GetTicks();

    SDL_Event event;
    while (SDL_PollEvent(&event))
    {
      if (event.type == SDL_QUIT)
        running = false;
      else if (event.type == SDL_KEYDOWN)
      {
        switch (event.key.keysym.sym)
        {
        case SDLK_ESCAPE:
        case SDLK_q:
          running = false;
          break;
        case SDLK_RIGHT:
        case SDLK_SPACE:
          effects.crossfadeFromCurrent(CROSSFADE_FRAMES); // as the clock's "Show"
          startPattern(patterns.index() + 1, showClock);
          lastSwitch = SDL_GetTicks();
          break;
        case SDLK_LEFT:
          effects.crossfadeFromCurrent(CROSSFADE_FRAMES);
          startPattern(patterns.index() - 1, showClock);
          lastSwitch = SDL_GetTicks();
          break;
        case SDLK_p:
          pickRandomPalette();
          break;
        case SDLK_c:
          showClock = !showClock;
          startPattern(patterns.index(), showClock);
          break;
        }
      }
    }

    if (opt.autoAdvanceSeconds && SDL_GetTicks() - lastSwitch >= (Uint32)opt.autoAdvanceSeconds * 1000)
    {
      startPattern(patterns.index() + 1, showClock);
      lastSwitch = SDL_GetTicks();
    }

    // A new minute: redraw the digits, as the real clock would.
    if (showClock && localTime.minute() != shownMinute)
      startPattern(patterns.index(), showClock);

    patterns.drawFrame();
    digitPainter.paint(patterns.current().needsHalo()); // as the clock's drawing task
    present(win);
    frame++;

    if (opt.screenshot && frame >= opt.frames)
    {
      bool ok = saveScreenshot(win, opt.screenshot);
      closeWindow(win);
      return ok ? 0 : 1;
    }

    // Window title doubles as a status line.
    fpsFrames++;
    if (SDL_GetTicks() - fpsStart >= 1000)
    {
      char title[128];
      std::snprintf(title, sizeof(title), "Clock emulator - %s (%d/%d) - %d fps",
                    patterns.current().name(), patterns.index() + 1, patterns.count(), fpsFrames);
      SDL_SetWindowTitle(win.window, title);
      fpsFrames = 0;
      fpsStart = SDL_GetTicks();
    }

    const Uint32 elapsed = SDL_GetTicks() - frameStart;
    if (elapsed < frameMs)
      SDL_Delay(frameMs - elapsed);
  }

  closeWindow(win);
  return 0;
}

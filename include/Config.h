#pragma once
// ============================================================================
//  Ultimate ESP32 Clock - user settings
//  Everything you are likely to want to change lives in this one file.
// ============================================================================

#include <stdint.h>

// ---- Panel ------------------------------------------------------------------
constexpr int MATRIX_WIDTH = 64;
constexpr int MATRIX_HEIGHT = 64;

constexpr int MATRIX_CENTER_X = MATRIX_WIDTH / 2;
constexpr int MATRIX_CENTER_Y = MATRIX_HEIGHT / 2;
// The pixel just up/left of centre (31,31 on a 64x64 panel).
constexpr uint8_t MATRIX_CENTRE_X = MATRIX_CENTER_X - 1;
constexpr uint8_t MATRIX_CENTRE_Y = MATRIX_CENTER_Y - 1;

// Row scan pattern passed to PxMATRIX::begin() (1/32 scan for 64x64 panels).
constexpr uint8_t DISPLAY_ROW_PATTERN = 32;
// How long each row is lit per refresh, and how often the refresh ISR runs.
// Each refresh sends one colour bit-plane (PxMATRIX_COLOR_DEPTH, set in
// platformio.ini), so full images/s = 1e6 / (REFRESH_US * COLOR_DEPTH).
// REFRESH_US must stay above the longest refresh, or refreshes overrun and
// come unevenly - the tuning console (Display.h) prints the timing.
constexpr uint16_t DISPLAY_SHOW_TIME = 10;
constexpr uint32_t DISPLAY_REFRESH_US = 2800;

// Microseconds to wait after switching each row-address line (A B C D E),
// so the panel's row selector settles before the row lights up. The SRYLED
// P2.5 64x64 (2121, 32S, "JJ V6") flickers badly - worst on dim colours and
// the bottom rows - with less than 2 on every line. (Panels with a JXI5020
// driver are reported to be fine with 0.)
#define DISPLAY_MUX_DELAY 2, 2, 2, 2, 2

// ---- Wiring (generic ESP32) -------------------------------------------------
// R0 -> GPIO13 and CLK -> GPIO14 are the ESP32 hardware SPI pins that
// PxMatrix uses automatically, so they are not passed in here.
//
//   HUB75 connector
//   |R0 |G0 |
//   |B0 |XXX|
//   |R1 |G1 |
//   |B1 | E |
//   | A | B |
//   | C | D |
//   |CLK|LAT|
//   |OE |GND|
constexpr uint8_t PIN_LAT = 22;
constexpr uint8_t PIN_OE = 2;
constexpr uint8_t PIN_A = 19;
constexpr uint8_t PIN_B = 23;
constexpr uint8_t PIN_C = 18;
constexpr uint8_t PIN_D = 5;
constexpr uint8_t PIN_E = 12;

// ---- Clock ------------------------------------------------------------------
// Olson timezone name, looked up online by ezTime.
#define CLOCK_TIMEZONE "Europe/London"
// Used if the online lookup fails (POSIX format, UK GMT/BST rules).
#define CLOCK_TIMEZONE_FALLBACK "GMT0BST,M3.5.0/1,M10.5.0"

// Where the clock is, for the Sky pattern's sun, moon and weather. Change it
// in the web dashboard; these are just the starting values (London).
constexpr float CLOCK_LATITUDE = 51.5f;
constexpr float CLOCK_LONGITUDE = -0.13f;

// How often to fetch the weather from Open-Meteo.
constexpr uint32_t WEATHER_REFRESH_MINUTES = 15;

// true = "1:15 PM" style, false = "13:15".
constexpr bool TWELVE_HOUR_FORMAT = true;

// true  = every digit re-animates each minute.
// false = only digits whose value changed re-animate.
constexpr bool FORCE_REFRESH = true;

// Text shown by the Tetris intro after boot.
#define INTRO_TEXT "CLOCK ESP"

// ---- WiFi setup portal ------------------------------------------------------
// If the clock can't join a saved network it starts this access point.
// Connect to it with a phone to choose your WiFi network.
#define WIFI_SETUP_AP_NAME "WiFiManagerAP"
#define WIFI_SETUP_AP_PASSWORD "password"

// ---- Over-the-air updates ---------------------------------------------------
// The clock accepts new firmware over WiFi: pio run -e ota -t upload
// (the upload address is in platformio.ini, env:ota).
#define OTA_HOSTNAME "ultimate-clock"
// Leave empty for no password. If you set one, also set the same value in
// platformio.ini (env:ota, upload_flags = --auth=...).
#define OTA_PASSWORD ""

// ---- Animation timing -------------------------------------------------------
// Time between frames of the falling-block clock animation.
constexpr uint32_t TETRIS_FRAME_MS = 50;
// ...and of the sand clock face (33 ms = 30 fps).
constexpr uint32_t SAND_FRAME_MS = 33;
// Time between frames of the background patterns (33 ms = 30 fps). A steady
// pace looks smoother than drawing as fast as possible, which varies with
// each pattern, and leaves time to spare. The emulator uses it too.
constexpr uint32_t PATTERN_FRAME_MS = 33;
// Transitions, in pattern frames (33 ms each): the pattern fades out before
// the digits fall, the next one fades in after, and "Show" crossfades.
constexpr uint16_t FADE_OUT_FRAMES = 12;  // 0.4 s
constexpr uint16_t FADE_IN_FRAMES = 15;   // 0.5 s
constexpr uint16_t CROSSFADE_FRAMES = 24; // 0.8 s
// How long each pattern gets in "Show off" mode (dashboard).
constexpr uint32_t DEMO_PATTERN_MS = 8000;
// After "Show" on the dashboard, a minute change within this long updates
// the digits in place and keeps the chosen pattern, instead of the falling
// blocks and the next pattern.
constexpr uint32_t SHOW_PATTERN_HOLD_MS = 20000;
// Background patterns pick a new random palette after this many frames
// (512 frames at 30 fps = about 17 seconds).
constexpr uint16_t PALETTE_CHANGE_FRAMES = 512;

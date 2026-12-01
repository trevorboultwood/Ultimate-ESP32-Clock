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
constexpr uint16_t DISPLAY_SHOW_TIME = 10;
constexpr uint32_t DISPLAY_REFRESH_US = 2000;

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

// ---- Animation timing -------------------------------------------------------
// Time between frames of the falling-block clock animation.
constexpr uint32_t TETRIS_FRAME_MS = 50;
// Background patterns pick a new random palette after this many frames.
constexpr uint16_t PALETTE_CHANGE_FRAMES = 512;

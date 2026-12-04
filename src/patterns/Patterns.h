#pragma once
// Declarations for every background pattern. Each one is implemented in its
// own .cpp file in this folder.

#include <FastLED.h>
#include "Config.h"
#include "Pattern.h"
#include "Sky.h"

// Spinning radar sweep.
class RadarPattern : public Pattern
{
public:
  const char *name() const override { return "Radar"; }
  void draw() override;

private:
  byte theta_ = 0;
  byte hueOffset_ = 0;
};

// Rings of dots drifting at slightly different speeds.
class DriftPattern : public Pattern
{
public:
  const char *name() const override { return "Incremental drift"; }
  void draw() override;
};

// Classic demoscene plasma.
class PlasmaPattern : public Pattern
{
public:
  const char *name() const override { return "Plasma"; }
  void draw() override;
  bool needsHalo() const override { return true; }

private:
  uint16_t time_ = 0;
};

// Several snakes wandering around the screen.
class SnakePattern : public Pattern
{
public:
  const char *name() const override { return "Snake"; }
  void draw() override;

private:
  static const byte SNAKE_LENGTH = 16;
  static const int SNAKE_COUNT = 10;

  enum Direction
  {
    UP,
    DOWN,
    LEFT,
    RIGHT
  };

  struct Snake
  {
    struct Point
    {
      uint8_t x;
      uint8_t y;
    };
    Point pixels[SNAKE_LENGTH] = {};
    Direction direction = UP;

    void newDirection();
    void shuffleDown();
    void move();
    void erase();
    void draw(const CRGB colors[SNAKE_LENGTH]);
  };

  Snake snakes_[SNAKE_COUNT];
  CRGB colors_[SNAKE_LENGTH];
  uint8_t initialHue_ = 0;
};

// A dot tracing an infinity symbol.
class InfinityPattern : public Pattern
{
public:
  const char *name() const override { return "Infinity"; }
  void draw() override;
};

// A line driven by five oscillators, twisted into a spiral.
class SpiralPattern : public Pattern
{
public:
  const char *name() const override { return "Spiral"; }
  void start() override;
  void draw() override;

private:
  struct Oscillator
  {
    unsigned long takt; // ms between steps
    unsigned long lastMillis;
    unsigned long count;
    int delta;
    byte up;
    byte down;
  };

  void updateOscillators();

  // 0 = x1, 1 = y1, 2 = colour, 3 = x2, 4 = y2
  Oscillator osc_[5];
};

// Spirograph that splits into more and more arms.
class SpiroPattern : public Pattern
{
public:
  const char *name() const override { return "Spiro"; }
  void draw() override;

private:
  static constexpr uint8_t radiusX = MATRIX_WIDTH / 4;
  static constexpr uint8_t radiusY = MATRIX_HEIGHT / 4;
  static constexpr uint8_t minX = MATRIX_CENTER_X - radiusX;
  static constexpr uint8_t maxX = MATRIX_CENTER_X + radiusX + 1;
  static constexpr uint8_t minY = MATRIX_CENTER_Y - radiusY;
  static constexpr uint8_t maxY = MATRIX_CENTER_Y + radiusY + 1;

  byte theta1_ = 0;
  byte theta2_ = 0;
  byte hueOffset_ = 0;
  uint8_t spiroCount_ = 1;
  uint8_t spiroOffset_ = 0; // 256 / spiroCount_, which wraps to 0 for one arm
  bool spiroIncrement_ = false;
  bool handledChange_ = false;
};

// Rotating wireframe cube.
class CubePattern : public Pattern
{
public:
  CubePattern();
  const char *name() const override { return "Cube"; }
  void draw() override;

private:
  void rotateX(float angle);
  void rotateY(float angle);
  void rotateZ(float angle);
  void render();

  float points_[8][3];
  int mode_ = 0;
  int stepsLeft_ = 0;
};

// Perlin noise folded into a kaleidoscope.
class CaleidoscopePattern : public Pattern
{
public:
  const char *name() const override { return "Caleidoscope"; }
  void start() override;
  void draw() override;
  bool needsHalo() const override { return true; }

private:
  int16_t dx_ = 0;
  int16_t dy_ = 0;
  int16_t dz_ = 0;
};

// Plasma folded into a kaleidoscope (from the old pattern emulator).
class PlasmaCaleidoscopePattern : public Pattern
{
public:
  const char *name() const override { return "Plasma caleidoscope"; }
  void draw() override;
  bool needsHalo() const override { return true; }

private:
  uint16_t time_ = 0;
};

// Drifting Perlin noise, the palette repeated twice across it
// (from the old pattern emulator).
class NoisePattern : public Pattern
{
public:
  const char *name() const override { return "Noise"; }
  void start() override;
  void draw() override;
  bool needsHalo() const override { return true; }

private:
  int16_t dx_ = 0;
  int16_t dy_ = 0;
  int16_t dz_ = 0;
};

// Snow drifting down and settling on top of the digits.
class SnowPattern : public Pattern
{
public:
  const char *name() const override { return "Snow"; }
  void start() override;
  void draw() override;

private:
  struct Flake
  {
    float x, y, speed, phase;
  };
  static const int FLAKES = 110;

  bool isFree(int x, int y) const;
  void respawn(Flake &f, bool anywhere);

  Flake flakes_[FLAKES];
  uint8_t settled_[MATRIX_WIDTH][MATRIX_HEIGHT] = {}; // brightness, 0 = none
  uint32_t frame_ = 0;
};

// Falling sand that piles up around the digits, then drains away.
class SandPattern : public Pattern
{
public:
  const char *name() const override { return "Sand"; }
  void start() override;
  void draw() override;

private:
  bool isFree(int x, int y) const;
  void step();

  uint8_t grid_[MATRIX_WIDTH][MATRIX_HEIGHT] = {}; // palette index, 0 = empty
  float pourX_ = 0;
  float pourDir_ = 0.35f;
  uint8_t hue_ = 0;
  bool draining_ = false;
  bool leftToRight_ = false;
};

// Game of Life where the digits are permanently living cells.
class LifePattern : public Pattern
{
public:
  const char *name() const override { return "Life"; }
  void start() override;
  void draw() override;

private:
  bool alive(int x, int y) const;
  void seed(int cells);
  void generation();

  uint8_t age_[MATRIX_WIDTH][MATRIX_HEIGHT] = {}; // generations alive, 0 = dead
  uint32_t frame_ = 0;
  int lastPopulation_ = 0;
  int stableGenerations_ = 0;
};

// Green digital rain that flows round the digits.
class DigitalRainPattern : public Pattern
{
public:
  const char *name() const override { return "Digital rain"; }
  void start() override;
  void draw() override;

private:
  struct Drop
  {
    float y = 0, speed = 0;
    int8_t x = 0, side = 1;
    bool active = false;
  };
  Drop drops_[48];
};

// The real sky above the clock, with the current weather.
class SkyPattern : public Pattern
{
public:
  const char *name() const override { return "Sky"; }
  void start() override;
  void draw() override;
  bool needsHalo() const override { return true; } // readable on any sky

private:
  struct Star
  {
    uint8_t x, y, phase;
  };
  struct Particle
  {
    float x, y, speed;
  };

  void updateSky();

  Star stars_[50];
  Particle particles_[70];
  SkyPosition sun_ = {-30, 0};
  SkyPosition moon_ = {-30, 0};
  float phase_ = 0;
  uint32_t lastSkyUpdateMs_ = 0;
  uint32_t frame_ = 0;
  float cloudDrift_ = 0;
  uint8_t flash_ = 0;
};

// The digits are black holes: particles orbit and fall into the time.
class GravityPattern : public Pattern
{
public:
  const char *name() const override { return "Gravity"; }
  void start() override;
  void draw() override;
  bool needsHalo() const override { return true; }

private:
  struct Mass
  {
    float x, y, mass;
  };
  struct Particle
  {
    float x = 0, y = 0, vx = 0, vy = 0;
  };
  struct Flash
  {
    uint8_t x, y, life;
  };
  static const int MAX_MASSES = 8;
  static const int PARTICLES = 110;
  static const int MAX_FLASHES = 24;

  void findMasses();
  void spawn(Particle &p);

  Mass masses_[MAX_MASSES];
  int massCount_ = 0;
  Particle particles_[PARTICLES];
  Flash flashes_[MAX_FLASHES];
  int flashCount_ = 0;
  uint32_t frame_ = 0;
};

// Analogue clock face. Takes over the whole screen.
class AnalogClockPattern : public Pattern
{
public:
  const char *name() const override { return "Analog clock"; }
  void start() override;
  void draw() override;
  bool showsColon() const override { return false; }

private:
  byte previousHour_ = 0;
  byte previousMinute_ = 0;
  byte previousSecond_ = 0;
  bool needsDraw_ = true; // draw straight away after start()
};

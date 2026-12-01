#include "Patterns.h"
#include "Effects.h"
#include "Palette.h"

void SnakePattern::draw()
{
  fill_palette(colors_, SNAKE_LENGTH, initialHue_++, 5, currentPalette, 255, LINEARBLEND);

  for (int i = 0; i < SNAKE_COUNT; i++)
  {
    Snake &snake = snakes_[i];
    snake.erase();
    snake.shuffleDown();

    if (random(10) > 7)
      snake.newDirection();

    snake.move();
    snake.draw(colors_);
  }

  effects.ShowFrame();
}

void SnakePattern::Snake::newDirection()
{
  switch (direction)
  {
  case UP:
  case DOWN:
    direction = random(0, 2) == 1 ? RIGHT : LEFT;
    break;

  case LEFT:
  case RIGHT:
    direction = random(0, 2) == 1 ? DOWN : UP;
    break;
  }
}

void SnakePattern::Snake::shuffleDown()
{
  for (byte i = SNAKE_LENGTH - 1; i > 0; i--)
    pixels[i] = pixels[i - 1];
}

void SnakePattern::Snake::move()
{
  switch (direction)
  {
  case UP:
    pixels[0].y = (pixels[0].y + 1) % MATRIX_HEIGHT;
    break;
  case LEFT:
    pixels[0].x = (pixels[0].x + 1) % MATRIX_WIDTH;
    break;
  case DOWN:
    pixels[0].y = pixels[0].y == 0 ? MATRIX_HEIGHT - 1 : pixels[0].y - 1;
    break;
  case RIGHT:
    pixels[0].x = pixels[0].x == 0 ? MATRIX_WIDTH - 1 : pixels[0].x - 1;
    break;
  }
}

void SnakePattern::Snake::erase()
{
  for (byte i = 0; i < SNAKE_LENGTH; i++)
    effects.leds[XY(pixels[i].x, pixels[i].y)] = CRGB::Black;
}

void SnakePattern::Snake::draw(const CRGB colors[SNAKE_LENGTH])
{
  for (byte i = 0; i < SNAKE_LENGTH; i++)
  {
    // Fade towards the tail. This works on a copy: the old code faded the
    // shared colour array in place, so every snake after the first was
    // darker than the last.
    CRGB color = colors[i];
    color %= (255 - i * (255 / SNAKE_LENGTH));
    effects.leds[XY(pixels[i].x, pixels[i].y)] = color;
  }
}

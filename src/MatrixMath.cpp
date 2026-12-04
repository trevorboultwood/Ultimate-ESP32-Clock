#include "MatrixMath.h"
#include "Config.h"

uint16_t XY(uint8_t x, uint8_t y)
{
  if (x >= MATRIX_WIDTH || y >= MATRIX_HEIGHT)
    return 0;

  // Everything is offset by one so slot 0 can catch out-of-bounds writes.
  return (y * MATRIX_WIDTH) + x + 1;
}

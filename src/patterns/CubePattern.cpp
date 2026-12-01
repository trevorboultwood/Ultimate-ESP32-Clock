#include "Patterns.h"
#include "Effects.h"
#include "Palette.h"

// Cube geometry: centred on (X_OFF, Y_OFF, Z_OFF), half-size CUBE_SIZE.
static constexpr int Z_OFF = 150;
static constexpr int X_OFF = 0;
static constexpr int Y_OFF = 0;
static constexpr int CUBE_SIZE = 40;
// Distance to the projection plane (bigger = more zoomed in).
static constexpr int VIEW_PLANE = 64;
// Rotate this much per frame, for this many frames, before picking a new axis.
static constexpr float ROTATION_ANGLE = PI / 100;
static constexpr int ROTATION_STEPS = 100;

// Pairs of corner indices joined by an edge.
static const byte EDGES[12][2] = {
    {1, 3}, {0, 1}, {0, 2}, {0, 4}, {1, 5}, {2, 6},
    {2, 3}, {4, 6}, {4, 5}, {7, 6}, {7, 3}, {7, 5}};

CubePattern::CubePattern()
{
  const float corners[8][3] = {
      {X_OFF - CUBE_SIZE, Y_OFF + CUBE_SIZE, Z_OFF - CUBE_SIZE},
      {X_OFF + CUBE_SIZE, Y_OFF + CUBE_SIZE, Z_OFF - CUBE_SIZE},
      {X_OFF - CUBE_SIZE, Y_OFF - CUBE_SIZE, Z_OFF - CUBE_SIZE},
      {X_OFF + CUBE_SIZE, Y_OFF - CUBE_SIZE, Z_OFF - CUBE_SIZE},
      {X_OFF - CUBE_SIZE, Y_OFF + CUBE_SIZE, Z_OFF + CUBE_SIZE},
      {X_OFF + CUBE_SIZE, Y_OFF + CUBE_SIZE, Z_OFF + CUBE_SIZE},
      {X_OFF - CUBE_SIZE, Y_OFF - CUBE_SIZE, Z_OFF + CUBE_SIZE},
      {X_OFF + CUBE_SIZE, Y_OFF - CUBE_SIZE, Z_OFF + CUBE_SIZE}};
  memcpy(points_, corners, sizeof(points_));
}

// One rotation step per frame. (This used to run all 100 steps in a
// blocking loop, which froze the colon and time updates meanwhile.)
void CubePattern::draw()
{
  if (stepsLeft_ == 0)
  {
    mode_ = random(6); // pick an axis and direction
    stepsLeft_ = ROTATION_STEPS;
  }
  stepsLeft_--;

  switch (mode_)
  {
  case 0: rotateZ(ROTATION_ANGLE); break;
  case 1: rotateZ(2 * PI - ROTATION_ANGLE); break;
  case 2: rotateX(ROTATION_ANGLE); break;
  case 3: rotateX(2 * PI - ROTATION_ANGLE); break;
  case 4: rotateY(ROTATION_ANGLE); break;
  case 5: rotateY(2 * PI - ROTATION_ANGLE); break;
  }

  render();
}

void CubePattern::render()
{
  effects.ClearFrame();

  // Perspective-project each corner onto the panel.
  unsigned char projected[8][2];
  for (byte i = 0; i < 8; i++)
  {
    projected[i][0] = (unsigned char)((points_[i][0] * VIEW_PLANE / points_[i][2]) + (MATRIX_WIDTH / 2));
    projected[i][1] = (unsigned char)((points_[i][1] * VIEW_PLANE / points_[i][2]) + (MATRIX_HEIGHT / 2));
  }

  CRGB color = ColorFromCurrentPalette((30 - 2) * (240 / (MATRIX_WIDTH / 2)));
  for (const auto &edge : EDGES)
  {
    effects.BresenhamLine(projected[edge[0]][0], projected[edge[0]][1],
                          projected[edge[1]][0], projected[edge[1]][1], color);
  }

  effects.ShowFrame();
}

void CubePattern::rotateZ(float q)
{
  for (byte i = 0; i < 8; i++)
  {
    float tx = points_[i][0] - X_OFF;
    float ty = points_[i][1] - Y_OFF;
    float temp = tx * cos(q) - ty * sin(q);
    ty = tx * sin(q) + ty * cos(q);
    tx = temp;
    points_[i][0] = tx + X_OFF;
    points_[i][1] = ty + Y_OFF;
  }
}

void CubePattern::rotateY(float q)
{
  for (byte i = 0; i < 8; i++)
  {
    float tx = points_[i][0] - X_OFF;
    float tz = points_[i][2] - Z_OFF;
    float temp = tz * cos(q) - tx * sin(q);
    tx = tz * sin(q) + tx * cos(q);
    tz = temp;
    points_[i][0] = tx + X_OFF;
    points_[i][2] = tz + Z_OFF;
  }
}

void CubePattern::rotateX(float q)
{
  for (byte i = 0; i < 8; i++)
  {
    float ty = points_[i][1] - Y_OFF;
    float tz = points_[i][2] - Z_OFF;
    float temp = ty * cos(q) - tz * sin(q);
    tz = ty * sin(q) + tz * cos(q);
    ty = temp;
    points_[i][1] = ty + Y_OFF;
    points_[i][2] = tz + Z_OFF;
  }
}

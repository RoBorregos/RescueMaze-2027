#pragma once

#include <stdint.h>

enum class TileDirection : uint8_t {
  kUp = 0,
  kRight = 1,
  kDown = 2,
  kLeft = 3,
  kNone
};

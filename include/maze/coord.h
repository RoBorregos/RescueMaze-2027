#pragma once

#include <stdint.h>

struct coord {
  uint8_t x;
  uint8_t y;
  uint8_t z;
  bool operator==(const coord &o) const {
    return x == o.x && y == o.y && z == o.z;
  }
  bool operator!=(const coord &o) const {
    return x != o.x || y != o.y || z != o.z;
  }
  bool operator<(const coord &o) const {
    return x < o.x || (x == o.x && y < o.y) ||
           (x == o.x && y == o.y && z < o.z);
  }
};

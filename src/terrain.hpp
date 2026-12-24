// Heights of a heightmap, the same ones that the physics uses.
#pragma once

#include <memory>
#include <vector>

#include "robosim/core.h"

namespace robosim {

struct Heights {
  uint32_t columns = 0, rows = 0;  // row 0 at the lowest y
  std::vector<float> values;       // metres
  double size[2] = {};             // metres, between the outer points
  float lowest = 0, highest = 0;
  // The highest point of each square of kBlock x kBlock cells, its edges too: rays pass above most of them.
  static constexpr uint32_t kBlock = 16;
  uint32_t blocks = 0;  // in a row
  std::vector<float> tops;
  float At(uint32_t x, uint32_t y) const { return values[size_t{y} * columns + x]; }
};

// Shared between callers with the same file and size. Throws std::runtime_error.
std::shared_ptr<const Heights> ReadHeights(const rs_visual &visual);

}  // namespace robosim

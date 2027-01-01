// What the ground is at a place: soil, grass, rock, water and so on, for training data.
#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "backend.hpp"

namespace robosim {

enum GroundKind : uint8_t { kNoGround, kSoil, kGrass, kCrops, kRock, kStones, kSand, kSnow, kWater, kRoad, kUnknownGround };
constexpr char kGroundKinds[] = "0 no ground, 1 soil, 2 grass, 3 crops, 4 rock, 5 stones, 6 sand, 7 snow and ice, 8 water, 9 road, 10 unknown";

/// What a surface of the library is, by its name.
GroundKind KindOfSurface(const std::string &name);

/// The map of a ground that tells what lies and grows where, see docs/grounds.md.
class GroundMapOf {
 public:
  explicit GroundMapOf(const GroundLook &look);  // empty when there is no map
  /// x, y: metres on the ground itself; season: months as in rs_weather. Where the map has only the images of the ground, rock on slopes.
  GroundKind At(double x, double y, double season, double steep) const;

 private:
  double west_ = 0, north_ = 0, size_ = 0;
  uint32_t width_ = 0, height_ = 0, kinds_ = 0;
  std::vector<uint16_t> field_;
  std::vector<uint8_t> kind_;  // of each half month and field
};

}  // namespace robosim

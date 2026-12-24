// Marks that programs draw into the scene, with the services of Gazebo's window: /marker,
// /marker_array and /marker/list.
#pragma once

#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "robosim/core.h"

namespace robosim {

// What a host gets; `view` is the first member, so the public pointer is also the owner's.
struct MarkerSet {
  rs_marker_set view{};
  std::vector<rs_marker> markers;
  std::vector<std::shared_ptr<const void>> kept;  // what they point to
};

class MarkerBoard {
 public:
  MarkerBoard();
  ~MarkerBoard();
  // Null when nothing changed since the version `seen`. Drops the markers whose time is over.
  std::unique_ptr<MarkerSet> Get(uint64_t seen, int64_t sim_time_ns, const std::vector<rs_entity> &entities) const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace robosim

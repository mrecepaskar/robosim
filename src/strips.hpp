// What machines leave behind in the fields: a combine turns standing corn into stubble, a plough stubble into soil. In a model
//   <robosim:works width="5.4" at="4.2" makes="stubble"/>        at: metres before its middle where the tool is
// and in a world, for what was done before it begins
//   <robosim:worked points="0,0 200,0" width="5.4" makes="soil"/>
#pragma once

#include <mutex>
#include <vector>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>

#include "robosim/core.h"

namespace robosim {

class Strips {
 public:
  void ReadScene(const gz::sim::EntityComponentManager &ecm);
  void PostUpdate(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm);
  /// How many there are, the oldest first; `out` may be null. `version` changes with them.
  uint32_t Read(rs_strip *out, uint32_t most, uint64_t *version) const;

 private:
  struct Tool {
    gz::sim::Entity model;
    double width, at;
    int32_t makes;
    int64_t strip = -1;      // the number of the one that grows, counted from the first
    double was[2] = {0, 0};  // where the tool was when the strip was last made longer
    bool known = false;
    double begins[2] = {0, 0};  // the way its strip took at first
  };
  void Add(const rs_strip &strip);
  mutable std::mutex mutex_;
  std::vector<Tool> tools_;
  std::vector<rs_strip> strips_, before_;
  int64_t gone_ = 0;  // how many old ones were given up
  uint64_t version_ = 1;
  bool world_read_ = false;
};

}  // namespace robosim

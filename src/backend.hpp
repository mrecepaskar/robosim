// What a simulation engine must provide. gz-sim is the first implementation;
// our own engine replaces it behind this interface, one part at a time.
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "robosim/core.h"

namespace robosim {

struct Snapshot {
  int64_t sim_time_ns = 0;
  uint64_t scene_version = 0;
  double requested_rtf = 1.0;
  std::vector<rs_entity> entities;
  std::vector<rs_visual> visuals;
  std::vector<rs_entity_pose> poses;
};

class Backend {
 public:
  virtual ~Backend() = default;
  virtual void Step(uint32_t steps) = 0;
  virtual void SetPaused(bool paused) = 0;
  virtual bool Paused() const = 0;
  // The snapshot is immutable; a new one is published after every step.
  virtual std::shared_ptr<const Snapshot> Latest() const = 0;
  virtual const std::string &WorldName() const = 0;
  virtual int64_t StepSizeNs() const = 0;
};

// Throws std::runtime_error when the world cannot be loaded.
std::unique_ptr<Backend> MakeGzBackend(const std::string &world_file,
                                       const std::string &server_config);

}  // namespace robosim

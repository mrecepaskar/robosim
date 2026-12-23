// LiDAR sensors: cast rays through the scene on a worker thread and publish.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include <gz/transport/Node.hh>
#include <sdf/Sensor.hh>

#include "robosim/core.h"

namespace robosim {

struct LidarSpec {
  rs_id id;
  sdf::Sensor sensor;
  std::string scope;    // default topic prefix
  std::string tf_name;  // default frame
};

class LidarSystem {
 public:
  explicit LidarSystem(gz::transport::Node &node);
  ~LidarSystem();
  // The scene changed. Known sensors keep their publishers.
  void SetScene(const std::vector<LidarSpec> &lidars, std::shared_ptr<const std::vector<rs_visual>> visuals);
  // Call after every step. Starts the scans that are due and wanted; waits only
  // when the previous ones are not done, so no scan is ever left out.
  void Update(int64_t sim_time_ns, const std::vector<rs_entity_pose> &poses);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace robosim

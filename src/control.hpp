// Joints and speeds for programs that control a robot step by step.
#pragma once

#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <vector>

#include <gz/math/Vector3.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Types.hh>

#include "robosim/core.h"

namespace robosim {

class Control {
 public:
  // On the physics thread, around every step.
  void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm);
  void PostUpdate(const gz::sim::EntityComponentManager &ecm);
  void Forget();  // the world went back to its start

  // True when the model is new here: its numbers come with the next update.
  bool Watch(rs_id model);
  std::vector<rs_axis> Axes(rs_id model) const;
  bool Velocity(rs_id model, double linear[3], double angular[3]) const;
  void Move(rs_id model, const double linear[3], const double angular[3]);
  void Push(rs_id joint, double effort);
  void Place(rs_id joint, double position, double velocity);

 private:
  struct Axis {
    rs_axis view{};
    rs_id model = 0;
    double effort = 0;
    std::optional<std::pair<double, double>> place;
  };
  struct Body {
    rs_id link = 0;
    double linear[3] = {}, angular[3] = {};
  };
  Axis &Find(rs_id joint);
  mutable std::mutex mutex_;
  std::set<rs_id> fresh_;
  std::map<rs_id, Body> bodies_;  // by model
  std::map<rs_id, Axis> axes_;
  std::map<rs_id, std::pair<gz::math::Vector3d, gz::math::Vector3d>> moves_;  // by model, for the next step
  std::set<rs_id> moved_;                                                       // in the last one
};

}  // namespace robosim

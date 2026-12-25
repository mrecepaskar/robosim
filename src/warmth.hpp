// Motors, engines and tyres that get warm by their work. Infrared cameras see it.
//
//   motors of propellers   by the power that the air takes; visuals of the rotor or beside its axis with "motor" or "bell" in their name
//   tyres                  of models with a drive, by the speed
//   anything else          <robosim:warms by="engine" to="40" after="240" from="1"/> in a <visual>: `to` kelvin above the air at full
//                          work, reached with `after` seconds, `from` the share at the start. by: engine, motor, tyre, always
#pragma once

#include <memory>
#include <unordered_map>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>

#include "robosim/core.h"

namespace robosim {

using Warm = std::unordered_map<rs_id, float>;  // kelvin, by visual

class Warmth {
 public:
  Warmth();
  ~Warmth();
  void ReadScene(const gz::sim::EntityComponentManager &ecm);
  /// After every step.
  void PostUpdate(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm);
  /// Null when nothing in the world works.
  std::shared_ptr<const Warm> Now() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace robosim

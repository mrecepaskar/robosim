// Motors and propellers of a flying model that fail or lose a piece: rs_tell "motor".
#pragma once

#include <memory>
#include <string>

#include <gz/sim/EntityComponentManager.hh>

namespace robosim {

class MotorFaults {
 public:
  MotorFaults();
  ~MotorFaults();
  void PreUpdate(gz::sim::EntityComponentManager &ecm);
  /// "model=x500_0 motor=2 speed=0"; without a model it lists those that have motors, without a motor all of the model.
  std::string Tell(const std::string &words);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace robosim

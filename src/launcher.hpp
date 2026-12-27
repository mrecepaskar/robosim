// Throws aeroplanes that have no wheels, as a hand or a catapult does:
//
//   <model> <robosim:launch speed="14" pitch="15" height="1.7" length="1.6"/> </model>
//
// Once its motor is told to turn (an autopilot is armed) the plane is lifted, held with its nose up, and thrown forwards; docs/aircraft.md.
#pragma once

#include <memory>
#include <string>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>

namespace robosim {

class Launchers {
 public:
  Launchers();
  ~Launchers();
  void ReadScene(const gz::sim::EntityComponentManager &ecm);
  void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm);
  /// "", "model=x speed=15 pitch=12 height=1.7 length=2 auto=no", "model=x now", "model=x off".
  std::string Tell(const std::string &words);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace robosim

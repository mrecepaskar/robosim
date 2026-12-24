// Errors and faults of the sensors of models (errors.hpp), and which satellites their receivers see.
#pragma once

#include <functional>
#include <memory>
#include <string>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>

#include "errors.hpp"
#include "rays.hpp"

namespace robosim {

/// Where the satellites of GPS and Galileo stand: planes, heights and tilts as they are, the places in them evenly spread.
struct Satellite {
  Vec3 way;      // east, north, up
  double rise;   // radians above the horizon
};
std::vector<Satellite> SatellitesOver(double latitude, double longitude, double seconds);

/// What stands in the way to one: nothing, leaves, something solid.
enum class Sight { kOpen, kLeaves, kBlocked };
/// `jamming` in dB; `look` gets a way as east, north, up.
Reception ReceiveAt(double latitude, double longitude, double seconds, double jamming, const std::function<Sight(const Vec3 &)> &look);

class Faults {
 public:
  /// Looks from a place along a way in the world.
  using Look = std::function<Sight(const Vec3 &from, const Vec3 &way)>;
  explicit Faults(Look look);
  ~Faults();
  void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm);
  /// "sensor=x500_0/imu_sensor gyro_bias=2", "sensor=... clear"; without a sensor it lists them.
  std::string Tell(const std::string &words);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace robosim

// Vehicles that drive by themselves: rs_tell "route", or in a model or the world
//   <robosim:route model="van" points="0,0 40,0 40,30" speed="8" loop="yes"/>
#pragma once

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>

namespace robosim {

class Routes {
 public:
  /// Forward and turning speed (m/s, rad/s) for the drive of a model. Throws when it has none.
  using Drive = std::function<void(gz::sim::Entity model, double forward, double turning)>;
  /// Metres to the first thing that stands in the way and is not the model itself, or infinity, and the model that it is.
  using Ahead = std::function<double(gz::sim::Entity model, const double from[3], const double way[3], double far, gz::sim::Entity &what)>;
  Routes(Drive drive, Ahead ahead);
  ~Routes();
  void ReadScene(const gz::sim::EntityComponentManager &ecm);
  void PostUpdate(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm);
  /// "model=van points="0,0 40,0" speed=8 loop=yes", "stop=van"; docs/routes.md.
  std::string Tell(const std::string &words);
  /// Routes that were told since the last call, to be written into the file of the world.
  bool Changed(std::vector<std::string> &routes);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

/// The way of a vehicle through some points: corners are rounded, and each place knows how fast it may be passed.
struct Way {
  struct Place {
    double x, y, along, fastest;
  };
  std::vector<Place> places;  // about every quarter of `tight`
  bool loop = false;
  double length = 0;
  /// `tight`: the smallest circle that the vehicle can drive, as a radius.
  Way(const std::vector<std::pair<double, double>> &points, bool loop, double speed, double tight);
  Place At(double along) const;
  /// The nearest place, looked for from `from` on for `most` metres.
  double Nearest(double x, double y, double from, double most) const;
};

}  // namespace robosim

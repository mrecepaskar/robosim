// The temperature of the air: at the ground, with height, and over time; and what it does to rain, snow and the ground.
//
//   at the ground   what the user gives, or the standard atmosphere for the elevation of the world
//   over time       constant, a daily curve, a way to another temperature, or a measured table that starts again at its end
//   with height     6.5 degrees less for each kilometre, unless given
//   pressure        follows from it (barometric formula), and so does the density that propellers and wings feel
//   rain or snow    below 0 degrees all of it is snow, above 2 none; between them both fall
//
// The core moves ClimateNow on in every step and hangs it on the world entity; the systems of the models read it there.
#pragma once

#include <algorithm>
#include <cmath>
#include <istream>
#include <ostream>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Component.hh>
#include <gz/sim/components/Factory.hh>
#include <gz/sim/components/SphericalCoordinates.hh>

namespace robosim {

constexpr double kZeroCelsius = 273.15;

/// The air above one place on the ground: temperature, pressure and density at any height.
struct ClimateNow {
  double ground = 288.15;    // K at z = 0
  double lapse = 0.0065;     // K less for each metre up
  double pressure = 101325;  // Pa at z = 0
  double usual = 1.225;      // kg/m3 at z = 0 in the standard atmosphere
  double humidity = 0.5;     // 0 to 1
  bool given = false;        // the user has set it
  double water = 0;          // 0 to 1: drops or wet flakes in the air, which freeze to what is cold

  double Kelvin(double z) const { return std::max(ground - lapse * z, 180.0); }
  double Pressure(double z) const {
    constexpr double k = 9.80665 / 287.053;
    if (std::fabs(lapse) < 1e-7) return pressure * std::exp(-k * z / ground);
    return pressure * std::pow(Kelvin(z) / ground, k / lapse);
  }
  double Density(double z) const { return Pressure(z) / (287.053 * Kelvin(z)); }
  /// Of the density that the numbers of motors and wings are made for.
  double Share(double z) const { return Density(z) / usual; }
  static ClimateNow Standard(double elevation) {
    ClimateNow c;
    c.ground = 288.15 - 0.0065 * elevation, c.pressure = 101325 * std::pow(c.ground / 288.15, 5.25588);
    c.usual = c.Density(0);
    return c;
  }
};
inline std::ostream &operator<<(std::ostream &out, const ClimateNow &) { return out; }
inline std::istream &operator>>(std::istream &in, ClimateNow &) { return in; }
using ClimateNowComponent = gz::sim::components::Component<ClimateNow, class ClimateNowTag>;
GZ_SIM_REGISTER_COMPONENT("robosim.ClimateNow", ClimateNowComponent)

/// For systems of models.
inline ClimateNow ClimateOf(const gz::sim::EntityComponentManager &ecm) {
  const auto world = gz::sim::worldEntity(ecm);
  if (const auto now = ecm.Component<ClimateNowComponent>(world)) return now->Data();
  const auto where = ecm.Component<gz::sim::components::SphericalCoordinates>(world);
  return ClimateNow::Standard(where ? where->Data().ElevationReference() : 0);
}

}  // namespace robosim

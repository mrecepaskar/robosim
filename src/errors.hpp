// What is wrong with a sensor: the errors of a real one, and faults. They stand in <robosim:errors .../> in its <sensor>, or come while the
// simulation runs (rs_tell "sensor"). The core hangs them on the sensor's entity, and the systems that make the measurements read them there.
//
//   all            dead (says nothing), stuck (says the last value again and again)
//   imu            accel_bias (m/s2), gyro_bias (deg/s), accel_scale, gyro_scale (%), misalignment (deg), accel_range (g), gyro_range (deg/s),
//                  accel_drift (m/s2 for each K from 25 C), gyro_drift (deg/s for each K), warms (K by its own heat, reached with 200 s)
//   navsat         accuracy (m, one sigma at best), satellites (yes: counts those in sight), jamming (dB), spoof (m: east,north,up), delay (s)
//   air_pressure   bias (Pa), drift (Pa for each K from 25 C), wander (Pa in an hour), airspeed (share of the dynamic pressure that gets in)
//   air_speed      bias (Pa), scale (%), blocked (0 to 1), ice (yes: freezes when it is cold and wet), heater (yes)
//   magnetometer   iron (uT, turns with the vehicle), soft (%), motors (uT when they take all their power)
//   altimeter, force_torque and the rest have none
#pragma once

#include <array>
#include <cmath>
#include <istream>
#include <map>
#include <ostream>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include <gz/math/Vector3.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/components/Component.hh>
#include <gz/sim/components/Factory.hh>

#include "words.hpp"

namespace robosim {

struct SensorErrors {
  std::map<std::string, std::vector<double>> values;
  bool Any() const { return !values.empty(); }
  double Of(const char *key, double usual = 0) const {
    const auto at = values.find(key);
    return at == values.end() || at->second.empty() ? usual : at->second[0];
  }
  /// Three numbers as they are; a single one points somewhere, always the same way for the same sensor.
  gz::math::Vector3d Way(const char *key, uint64_t seed) const {
    const auto at = values.find(key);
    if (at == values.end() || at->second.empty()) return gz::math::Vector3d::Zero;
    if (at->second.size() >= 3) return {at->second[0], at->second[1], at->second[2]};
    std::mt19937_64 random(seed * 2654435761u + std::string(key).size());
    std::normal_distribution<double> normal;
    gz::math::Vector3d way(normal(random), normal(random), normal(random));
    return way.Normalized() * at->second[0];
  }
};
inline std::ostream &operator<<(std::ostream &out, const SensorErrors &) { return out; }
inline std::istream &operator>>(std::istream &in, SensorErrors &) { return in; }
using SensorErrorsComponent = gz::sim::components::Component<SensorErrors, class SensorErrorsTag>;
GZ_SIM_REGISTER_COMPONENT("robosim.SensorErrors", SensorErrorsComponent)

inline const SensorErrors &ErrorsOf(const gz::sim::EntityComponentManager &ecm, gz::sim::Entity sensor) {
  static const SensorErrors none;
  const auto *found = ecm.Component<SensorErrorsComponent>(sensor);
  return found ? found->Data() : none;
}

/// What a receiver for satellites gets where it is; the core looks at the sky for it.
struct Reception {
  int satellites = 0;      // used
  int hidden = 0;          // above the horizon, but behind something
  double hdop = 1, vdop = 1.6;
  double echoes = 0;       // metres that signals over walls add, one sigma
};
inline std::ostream &operator<<(std::ostream &out, const Reception &) { return out; }
inline std::istream &operator>>(std::istream &in, Reception &) { return in; }
using ReceptionComponent = gz::sim::components::Component<Reception, class ReceptionTag>;
GZ_SIM_REGISTER_COMPONENT("robosim.Reception", ReceptionComponent)

/// What a battery does to the motors of its model, on the model's entity.
struct Supply {
  double push = 1;    // the motors turn so much faster or slower than with the voltage that their numbers are made for
  double load = 0;    // 0 to 1: of the strongest current
};
inline std::ostream &operator<<(std::ostream &out, const Supply &) { return out; }
inline std::istream &operator>>(std::istream &in, Supply &) { return in; }
using SupplyComponent = gz::sim::components::Component<Supply, class SupplyTag>;
GZ_SIM_REGISTER_COMPONENT("robosim.Supply", SupplyComponent)

/// What the motors of an aeroplane take from the battery, on the model's entity.
struct Drain {
  double watts = 0, most = 1;
};
inline std::ostream &operator<<(std::ostream &out, const Drain &) { return out; }
inline std::istream &operator>>(std::istream &in, Drain &) { return in; }
using DrainComponent = gz::sim::components::Component<Drain, class DrainTag>;
GZ_SIM_REGISTER_COMPONENT("robosim.Drain", DrainComponent)

/// How high an aeroplane is above what lies below it, on the model's entity. The aeroplane asks by hanging it there; the core looks.
struct GroundBelow {
  double height = 1e9;  // m, of the model's origin
};
inline std::ostream &operator<<(std::ostream &out, const GroundBelow &) { return out; }
inline std::istream &operator>>(std::istream &in, GroundBelow &) { return in; }
using GroundBelowComponent = gz::sim::components::Component<GroundBelow, class GroundBelowTag>;
GZ_SIM_REGISTER_COMPONENT("robosim.GroundBelow", GroundBelowComponent)

/// What is left of a motor and its propeller, on the joint that it turns: shares of a good one, and how many times as rough it runs.
struct MotorState {
  double speed = 1, thrust = 1, vibration = 1;
};
inline std::ostream &operator<<(std::ostream &out, const MotorState &) { return out; }
inline std::istream &operator>>(std::istream &in, MotorState &) { return in; }
using MotorStateComponent = gz::sim::components::Component<MotorState, class MotorStateTag>;
GZ_SIM_REGISTER_COMPONENT("robosim.MotorState", MotorStateComponent)
inline const MotorState &StateOf(const gz::sim::EntityComponentManager &ecm, gz::sim::Entity joint) {
  static const MotorState good;
  const auto *found = ecm.Component<MotorStateComponent>(joint);
  return found ? found->Data() : good;
}

/// A value that wanders around zero and forgets where it was after `seconds`.
class Wander {
 public:
  template <typename Random>
  double Step(double passed, double deviation, double seconds, Random &random) {
    std::normal_distribution<double> normal;
    if (!started_) return started_ = true, value_ = normal(random), value_ * deviation;
    const double keeps = std::exp(-passed / seconds);
    value_ = value_ * keeps + std::sqrt(1 - keeps * keeps) * normal(random);
    return value_ * deviation;
  }

 private:
  double value_ = 0;
  bool started_ = false;
};

}  // namespace robosim

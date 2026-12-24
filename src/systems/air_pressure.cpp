// The barometer. Without a <reference_altitude> it counts from the elevation of the world.
#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/components/AirPressureSensor.hh>
#include <sdf/AirPressure.hh>

#include "../wind.hpp"
#include "atmosphere.hpp"

namespace gz::sim::systems {

class AirPressure : public robosim::AirSensors<components::AirPressureSensor, msgs::FluidPressure> {
 public:
  AirPressure() : AirSensors("/air_pressure") {}

 private:
  void Measure(const EntityComponentManager &ecm, Entity entity, One &one, double passed, msgs::FluidPressure &out) override {
    const sdf::AirPressure *settings = one.sensor.AirPressureSensor();
    // A <reference_altitude> puts the sensor of this world higher or lower.
    const double higher = settings && settings->ReferenceAltitude() != 0 ? settings->ReferenceAltitude() - robosim::Elevation(ecm) : 0;
    const auto pose = worldPose(entity, ecm);
    const auto air = robosim::ClimateOf(ecm);
    double pressure = air.Pressure(higher + pose.Pos().Z());
    if (const auto &errors = robosim::ErrorsOf(ecm, entity); errors.Any()) {
      auto &state = states_[entity];
      pressure += errors.Of("bias") + errors.Of("drift") * (air.Kelvin(pose.Pos().Z()) - 298.15) + state.wander.Step(passed, errors.Of("wander"), 3600, state.random);
      if (const double share = errors.Of("airspeed"); share != 0) {
        // Air that flows past the box presses into it or sucks at it.
        const auto velocity = one.link.WorldLinearVelocity(ecm).value_or(math::Vector3d::Zero) - air_.At(ecm, pose.Pos());
        pressure += share * 0.5 * air.Density(pose.Pos().Z()) * velocity.SquaredLength();
      }
    }
    out.set_pressure(settings ? one.Noisy(settings->PressureNoise(), pressure, passed) : pressure);
    const double deviation = settings ? settings->PressureNoise().StdDev() : 0;
    out.set_variance(deviation * deviation);
  }

  struct State {
    robosim::Wander wander;
    std::mt19937_64 random{5};
  };
  std::unordered_map<Entity, State> states_;
  robosim::AirAround air_;
};

}  // namespace gz::sim::systems

GZ_ADD_PLUGIN(gz::sim::systems::AirPressure, gz::sim::System, gz::sim::ISystemPreUpdate, gz::sim::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(gz::sim::systems::AirPressure, "gz::sim::systems::AirPressure", "ignition::gazebo::systems::AirPressure")

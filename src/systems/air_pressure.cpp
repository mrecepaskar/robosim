// The barometer. Without a <reference_altitude> it counts from the elevation of the world.
#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/components/AirPressureSensor.hh>
#include <sdf/AirPressure.hh>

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
    const double pressure = robosim::ClimateOf(ecm).Pressure(higher + worldPose(entity, ecm).Pos().Z());
    out.set_pressure(settings ? one.Noisy(settings->PressureNoise(), pressure, passed) : pressure);
    const double deviation = settings ? settings->PressureNoise().StdDev() : 0;
    out.set_variance(deviation * deviation);
  }
};

}  // namespace gz::sim::systems

GZ_ADD_PLUGIN(gz::sim::systems::AirPressure, gz::sim::System, gz::sim::ISystemPreUpdate, gz::sim::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(gz::sim::systems::AirPressure, "gz::sim::systems::AirPressure", "ignition::gazebo::systems::AirPressure")

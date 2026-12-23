// A pitot tube along the x axis of the sensor. It feels the wind.
#include <gz/msgs/air_speed.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/components/AirSpeedSensor.hh>
#include <sdf/AirSpeed.hh>

#include "atmosphere.hpp"

namespace gz::sim::systems {

class AirSpeed : public robosim::AirSensors<components::AirSpeedSensor, msgs::AirSpeed> {
 public:
  AirSpeed() : AirSensors("/air_speed") {}

 private:
  void Measure(const EntityComponentManager &ecm, Entity entity, One &one, double passed, msgs::AirSpeed &out) override {
    const auto pose = worldPose(entity, ecm);
    const auto link = worldPose(one.link.Entity(), ecm);
    // Where the tube is, not where the link is: it moves when the link turns.
    math::Vector3d velocity = one.link.WorldLinearVelocity(ecm, link.Rot().RotateVectorReverse(pose.Pos() - link.Pos())).value_or(math::Vector3d::Zero);
    if (const auto wind = ecm.EntityByComponents(components::Wind()); wind != kNullEntity)
      if (const auto blows = ecm.Component<components::WorldLinearVelocity>(wind)) velocity -= blows->Data();
    const double speed = pose.Rot().RotateVectorReverse(velocity).X();
    const robosim::Air air(robosim::Elevation(ecm) + pose.Pos().Z());
    const double pressure = 0.5 * air.density * speed * std::fabs(speed);
    const sdf::AirSpeed *settings = one.sensor.AirSpeedSensor();
    out.set_diff_pressure(settings ? one.Noisy(settings->PressureNoise(), pressure, passed) : pressure);
    out.set_temperature(air.temperature);
  }
};

}  // namespace gz::sim::systems

GZ_ADD_PLUGIN(gz::sim::systems::AirSpeed, gz::sim::System, gz::sim::ISystemPreUpdate, gz::sim::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(gz::sim::systems::AirSpeed, "gz::sim::systems::AirSpeed", "ignition::gazebo::systems::AirSpeed")

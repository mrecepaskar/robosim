// A pitot tube along the x axis of the sensor. It feels the wind.
#include <gz/msgs/air_speed.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/components/AirSpeedSensor.hh>
#include <sdf/AirSpeed.hh>

#include "../wind.hpp"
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
    velocity -= air_.At(ecm, pose.Pos());
    const double speed = pose.Rot().RotateVectorReverse(velocity).X();
    const auto air = robosim::ClimateOf(ecm);
    double pressure = 0.5 * air.Density(pose.Pos().Z()) * speed * std::fabs(speed);
    if (const auto &errors = robosim::ErrorsOf(ecm, entity); errors.Any()) {
      const double around = air.Pressure(pose.Pos().Z()), celsius = air.Kelvin(pose.Pos().Z()) - robosim::kZeroCelsius;
      auto &tube = tubes_[entity];
      // Ice closes the hole within a minute or two when the air is wet and cold, and melts again.
      const bool freezes = errors.Of("ice") > 0 && errors.Of("heater") <= 0 && celsius < 0 && celsius > -25 && air.water > 0;
      if (freezes) tube.ice = std::min(tube.ice + passed * air.water / 90, 1.0);
      else if (celsius > 1 || errors.Of("heater") > 0) tube.ice = std::max(tube.ice - passed / 30, 0.0);
      const double blocked = std::clamp(std::max(errors.Of("blocked"), tube.ice), 0.0, 1.0);
      // The air in a closed tube keeps its pressure: then the speed grows with the height instead.
      if (blocked < 0.98) tube.inside = around + pressure;
      else pressure = tube.inside - around;
      if (blocked > 0 && blocked < 0.98) pressure *= 1 - blocked;
      pressure = pressure * (1 + errors.Of("scale") / 100) + errors.Of("bias");
    }
    const sdf::AirSpeed *settings = one.sensor.AirSpeedSensor();
    out.set_diff_pressure(settings ? one.Noisy(settings->PressureNoise(), pressure, passed) : pressure);
    out.set_temperature(air.Kelvin(pose.Pos().Z()));
  }

  struct Tube {
    double ice = 0, inside = 101325;
  };
  std::unordered_map<Entity, Tube> tubes_;
  robosim::AirAround air_;
};

}  // namespace gz::sim::systems

GZ_ADD_PLUGIN(gz::sim::systems::AirSpeed, gz::sim::System, gz::sim::ISystemPreUpdate, gz::sim::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(gz::sim::systems::AirSpeed, "gz::sim::systems::AirSpeed", "ignition::gazebo::systems::AirSpeed")

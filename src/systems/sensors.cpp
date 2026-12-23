// Many Gazebo worlds ask for the system that draws for cameras and LiDARs. The host and the core
// do that here, so this one with the same name does nothing.
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>

namespace gz::sim::systems {
class Sensors : public System, public ISystemConfigure {
  void Configure(const Entity &, const std::shared_ptr<const sdf::Element> &, EntityComponentManager &, EventManager &) override {}
};
}  // namespace gz::sim::systems

GZ_ADD_PLUGIN(gz::sim::systems::Sensors, gz::sim::System, gz::sim::ISystemConfigure)
GZ_ADD_PLUGIN_ALIAS(gz::sim::systems::Sensors, "gz::sim::systems::Sensors", "ignition::gazebo::systems::Sensors")

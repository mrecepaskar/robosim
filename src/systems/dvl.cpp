// Worlds with a Doppler velocity log ask for a system that draws depth pictures for it. The core
// measures with rays instead (dvl.cpp), so this one with the same name does nothing.
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>

namespace gz::sim::systems {
class DopplerVelocityLogSystem : public System, public ISystemConfigure {
  void Configure(const Entity &, const std::shared_ptr<const sdf::Element> &, EntityComponentManager &, EventManager &) override {}
};
}  // namespace gz::sim::systems

GZ_ADD_PLUGIN(gz::sim::systems::DopplerVelocityLogSystem, gz::sim::System, gz::sim::ISystemConfigure)
GZ_ADD_PLUGIN_ALIAS(gz::sim::systems::DopplerVelocityLogSystem, "gz::sim::systems::DopplerVelocityLogSystem")

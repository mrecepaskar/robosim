// Keeps Gazebo from crashing when a body that touches another one is removed while the world stands.
//
// Its physics system reads the contacts of the last step in every update, also when no step was made.
// After a removal these still point to the shapes that are gone. So from a removal to the next step
// nobody asks for contacts while the physics system has its turn.
#pragma once

#include <limits>
#include <vector>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/ContactSensorData.hh>

namespace robosim {

class StaleContacts : public gz::sim::System,
                      public gz::sim::ISystemConfigurePriority,
                      public gz::sim::ISystemReset,
                      public gz::sim::ISystemPreUpdate,
                      public gz::sim::ISystemUpdate {
 public:
  // After everybody else, so that it sees their removals and comes after the physics.
  PriorityType ConfigurePriority() override { return std::numeric_limits<PriorityType>::max(); }

  void Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &) override {
    stale_ = true, asked_.clear();  // what came after the start is removed
  }

  void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override {
    stale_ = info.paused && (stale_ || ecm.HasEntitiesMarkedForRemoval());
    if (!stale_) return;
    ecm.Each<Data>([&](const gz::sim::Entity &id, const Data *) {
      asked_.push_back(id);
      return true;
    });
    for (const auto id : asked_) ecm.RemoveComponent<Data>(id);
  }

  void Update(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &ecm) override {
    for (const auto id : asked_)
      if (ecm.HasEntity(id)) ecm.CreateComponent(id, Data());
    asked_.clear();
  }

 private:
  using Data = gz::sim::components::ContactSensorData;
  bool stale_ = false;
  std::vector<gz::sim::Entity> asked_;
};

}  // namespace robosim

// What nobody sees of a running world: where bodies touch, and the frames and masses of a model.
#pragma once

#include <memory>
#include <vector>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Types.hh>

#include "robosim/core.h"

namespace robosim {

class Insight {
 public:
  Insight();
  ~Insight();

  // On the physics thread, around every step.
  void PreUpdate(gz::sim::EntityComponentManager &ecm);
  void PostUpdate(const gz::sim::EntityComponentManager &ecm);
  void Forget();  // the world went back to its start

  // From any thread. Both cost time in every step, so they are only kept up to date on demand.
  void WatchContacts(bool on);
  std::vector<rs_contact> Contacts() const;
  std::vector<rs_frame> Frames(rs_id model);  // of the model asked for last, from the next step on

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace robosim

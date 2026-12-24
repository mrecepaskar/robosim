#include "control.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/AngularVelocityCmd.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointAxis.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointPositionReset.hh>
#include <gz/sim/components/JointType.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityReset.hh>
#include <gz/sim/components/LinearVelocityCmd.hh>
#include <gz/sim/components/Name.hh>
#include <sdf/JointAxis.hh>

namespace robosim {
using gz::sim::Entity;
namespace components = gz::sim::components;

void Control::PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) {
  std::lock_guard lock(mutex_);
  for (const rs_id model : fresh_) {
    Body &body = bodies_[model];
    body.link = gz::sim::Model(model).CanonicalLink(ecm);
    if (body.link != gz::sim::kNullEntity) gz::sim::Link(body.link).EnableVelocityChecks(ecm);
    ecm.Each<components::Joint, components::Name, components::JointType, components::JointAxis>(
        [&](const Entity &id, const auto *, const auto *name, const auto *type, const auto *axis) {
          if (type->Data() != sdf::JointType::REVOLUTE && type->Data() != sdf::JointType::CONTINUOUS && type->Data() != sdf::JointType::PRISMATIC) return true;
          if (gz::sim::topLevelModel(id, ecm) != model) return true;
          Axis a;
          a.model = model;
          a.view.id = id;
          std::snprintf(a.view.name, sizeof a.view.name, "%s", name->Data().c_str());
          a.view.slides = type->Data() == sdf::JointType::PRISMATIC;
          a.view.lower = axis->Data().Lower(), a.view.upper = axis->Data().Upper(), a.view.strongest = axis->Data().Effort();
          axes_[id] = a;
          return true;
        });
  }
  fresh_.clear();
  for (auto at = axes_.begin(); at != axes_.end();) {
    auto &[id, a] = *at;
    if (!ecm.HasEntity(id)) {
      at = axes_.erase(at);
      continue;
    }
    ++at;
    // A reset of the world takes these away.
    if (!ecm.Component<components::JointPosition>(id)) ecm.CreateComponent(id, components::JointPosition());
    if (!ecm.Component<components::JointVelocity>(id)) ecm.CreateComponent(id, components::JointVelocity());
    if (info.paused) continue;  // commands would stay and add up
    if (a.effort != 0) {
      // On top of what the systems of the model do in this step.
      const auto *others = ecm.Component<components::JointForceCmd>(id);
      ecm.SetComponentData<components::JointForceCmd>(id, {a.effort + (others && !others->Data().empty() ? others->Data()[0] : 0)});
    }
    if (a.place) {
      ecm.SetComponentData<components::JointPositionReset>(id, {a.place->first});
      ecm.SetComponentData<components::JointVelocityReset>(id, {a.place->second});
      a.place.reset();
    }
  }
  if (info.paused) return;
  for (const rs_id model : moved_) {  // one step is enough: longer, it would hold the model like a hand
    ecm.RemoveComponent<components::LinearVelocityCmd>(model);
    ecm.RemoveComponent<components::AngularVelocityCmd>(model);
  }
  moved_.clear();
  for (const auto &[model, v] : moves_) {
    if (!ecm.HasEntity(model)) continue;
    const auto back = gz::sim::worldPose(model, ecm).Rot().Inverse();
    ecm.SetComponentData<components::LinearVelocityCmd>(model, back * v.first);
    ecm.SetComponentData<components::AngularVelocityCmd>(model, back * v.second);
    moved_.insert(model);
  }
  moves_.clear();
}

void Control::PostUpdate(const gz::sim::EntityComponentManager &ecm) {
  std::lock_guard lock(mutex_);
  for (auto &[id, a] : axes_) {
    if (const auto *at = ecm.Component<components::JointPosition>(id); at && !at->Data().empty()) a.view.position = at->Data()[0];
    if (const auto *speed = ecm.Component<components::JointVelocity>(id); speed && !speed->Data().empty()) a.view.velocity = speed->Data()[0];
  }
  for (auto &[id, b] : bodies_) {
    const gz::sim::Link link(b.link);
    const auto v = link.WorldLinearVelocity(ecm).value_or(gz::math::Vector3d::Zero), w = link.WorldAngularVelocity(ecm).value_or(gz::math::Vector3d::Zero);
    for (int k = 0; k < 3; ++k) b.linear[k] = v[k], b.angular[k] = w[k];
  }
}

void Control::Forget() {
  std::lock_guard lock(mutex_);
  for (auto &[id, a] : axes_) a.effort = 0, a.place.reset();
  for (const auto &[id, b] : bodies_) fresh_.insert(id);
  moves_.clear(), moved_.clear();
}

bool Control::Watch(rs_id model) {
  std::lock_guard lock(mutex_);
  if (bodies_.count(model)) return false;
  fresh_.insert(model);
  return true;
}

std::vector<rs_axis> Control::Axes(rs_id model) const {
  std::lock_guard lock(mutex_);
  std::vector<rs_axis> out;
  for (const auto &[id, a] : axes_)
    if (a.model == model) out.push_back(a.view);
  return out;
}

bool Control::Velocity(rs_id model, double linear[3], double angular[3]) const {
  std::lock_guard lock(mutex_);
  const auto at = bodies_.find(model);
  if (at == bodies_.end() || at->second.link == gz::sim::kNullEntity) return false;
  std::copy_n(at->second.linear, 3, linear), std::copy_n(at->second.angular, 3, angular);
  return true;
}

Control::Axis &Control::Find(rs_id joint) {
  const auto at = axes_.find(joint);
  if (at == axes_.end()) throw std::runtime_error("no such joint; ask for rs_axes of its model first");
  return at->second;
}

void Control::Move(rs_id model, const double linear[3], const double angular[3]) {
  std::lock_guard lock(mutex_);
  const gz::math::Vector3d v(linear[0], linear[1], linear[2]), w(angular[0], angular[1], angular[2]);
  if (!v.IsFinite() || !w.IsFinite()) throw std::runtime_error("not a number");
  moves_[model] = {v, w};
}

void Control::Push(rs_id joint, double effort) {
  std::lock_guard lock(mutex_);
  if (!std::isfinite(effort)) throw std::runtime_error("not a number");
  Axis &a = Find(joint);
  a.effort = a.view.strongest >= 0 ? std::clamp(effort, -a.view.strongest, a.view.strongest) : effort;
}

void Control::Place(rs_id joint, double position, double velocity) {
  std::lock_guard lock(mutex_);
  if (!std::isfinite(position + velocity)) throw std::runtime_error("not a number");
  Find(joint).place = {position, velocity};
}

}  // namespace robosim

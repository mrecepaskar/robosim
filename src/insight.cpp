#include "insight.hpp"

#include "found_file.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <set>

#include <gz/common/Util.hh>
#include <gz/math/Pose3.hh>
#include <gz/msgs/contacts.pb.h>
#include <gz/sim/Util.hh>
#include <gz/sim/components/ChildLinkName.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensor.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointAxis.hh>
#include <gz/sim/components/JointType.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Sensor.hh>
#include <gz/sim/components/Static.hh>
#include <sdf/Box.hh>
#include <sdf/Capsule.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Ellipsoid.hh>
#include <sdf/Geometry.hh>
#include <sdf/JointAxis.hh>
#include <sdf/Mesh.hh>
#include <sdf/Plane.hh>
#include <sdf/Sphere.hh>

namespace robosim {

using gz::math::Pose3d;
using gz::math::Vector3d;
using gz::sim::Entity;
using gz::sim::EntityComponentManager;
namespace components = gz::sim::components;

namespace {

void Set(const Vector3d &v, double *to) { to[0] = v.X(), to[1] = v.Y(), to[2] = v.Z(); }

rs_pose From(const Pose3d &p) {
  return {{p.Pos().X(), p.Pos().Y(), p.Pos().Z()}, {p.Rot().W(), p.Rot().X(), p.Rot().Y(), p.Rot().Z()}};
}

void Shape(const sdf::Geometry &g, rs_frame &f) {
  switch (g.Type()) {
    case sdf::GeometryType::BOX: f.shape = RS_SHAPE_BOX, Set(g.BoxShape()->Size(), f.size); break;
    case sdf::GeometryType::SPHERE: f.shape = RS_SHAPE_SPHERE, f.size[0] = f.size[1] = f.size[2] = g.SphereShape()->Radius(); break;
    case sdf::GeometryType::ELLIPSOID: f.shape = RS_SHAPE_SPHERE, Set(g.EllipsoidShape()->Radii(), f.size); break;
    case sdf::GeometryType::CYLINDER: f.shape = RS_SHAPE_CYLINDER, f.size[0] = g.CylinderShape()->Radius(), f.size[1] = g.CylinderShape()->Length(); break;
    // The length of a capsule goes without its round ends.
    case sdf::GeometryType::CAPSULE: f.shape = RS_SHAPE_CYLINDER, f.size[0] = g.CapsuleShape()->Radius(), f.size[1] = g.CapsuleShape()->Length(), f.size[2] = f.size[0]; break;
    case sdf::GeometryType::PLANE: f.shape = RS_SHAPE_PLANE, f.size[0] = g.PlaneShape()->Size().X(), f.size[1] = g.PlaneShape()->Size().Y(); break;
    case sdf::GeometryType::MESH: {
      f.shape = RS_SHAPE_MESH, Set(g.MeshShape()->Scale(), f.size);
      std::snprintf(f.mesh, sizeof f.mesh, "%s", FoundFile(gz::sim::asFullPath(g.MeshShape()->Uri(), g.MeshShape()->FilePath())).c_str());
      break;
    }
    default: break;
  }
}

// A frame, fixed to a link.
struct Fixed {
  rs_frame view{};
  Entity link = 0;
  Pose3d in_link;
};

}  // namespace

struct Insight::Impl {
  mutable std::mutex mutex;
  bool wanted = false, watching = false, grown = false;
  std::set<Entity> ours;  // collisions whose contacts nobody else asked for
  std::vector<rs_contact> contacts;
  rs_id model = 0, known = 0;
  std::vector<Fixed> frames;

  void Watch(EntityComponentManager &ecm) {
    if (!wanted) {
      for (const Entity id : ours)
        if (ecm.HasEntity(id)) ecm.RemoveComponent<components::ContactSensorData>(id);
      ours.clear(), contacts.clear();
      watching = false;
      return;
    }
    if (watching && !grown) return;
    watching = true, grown = false;
    // Contact sensors look after their own collisions.
    std::set<Entity> sensing;
    ecm.Each<components::ContactSensor, components::ParentEntity>([&](const Entity &, const auto *, const auto *link) {
      sensing.insert(link->Data());
      return true;
    });
    std::vector<Entity> fresh;
    ecm.Each<components::Collision, components::ParentEntity>([&](const Entity &id, const auto *, const auto *link) {
      if (sensing.count(link->Data()) || ecm.Component<components::ContactSensorData>(id)) return true;
      // One of two bodies that touch can always move, so the others need not be asked.
      const auto *still = ecm.Component<components::Static>(topLevelModel(id, ecm));
      if (!still || !still->Data()) fresh.push_back(id);
      return true;
    });
    for (const Entity id : fresh) ecm.CreateComponent(id, components::ContactSensorData()), ours.insert(id);
  }

  void ReadContacts(const EntityComponentManager &ecm) {
    contacts.clear();
    ecm.Each<components::Collision, components::ContactSensorData>([&](const Entity &id, const auto *, const auto *data) {
      for (const auto &c : data->Data().contact()) {
        const Entity other = c.collision2().id();
        // Two bodies that move both report the contact.
        if (other < id && ecm.Component<components::ContactSensorData>(other)) continue;
        for (int i = 0; i < c.position_size(); ++i) {
          rs_contact out{};
          out.models[0] = topLevelModel(id, ecm), out.models[1] = topLevelModel(other, ecm);
          const auto &p = c.position(i);
          Set({p.x(), p.y(), p.z()}, out.point);
          if (i < c.normal_size()) Set({c.normal(i).x(), c.normal(i).y(), c.normal(i).z()}, out.normal);
          if (i < c.depth_size()) out.depth = c.depth(i);
          if (i < c.wrench_size()) {
            const auto &f = c.wrench(i).body_1_wrench().force();
            Set({f.x(), f.y(), f.z()}, out.force);
          }
          contacts.push_back(out);
        }
      }
      return true;
    });
  }

  void FindFrames(const EntityComponentManager &ecm) {
    known = model;
    frames.clear();
    if (!model || !ecm.HasEntity(model)) return;
    const auto add = [&](Entity id, rs_frame_kind kind, const std::string &name, Entity link, const Pose3d &in_link) -> Fixed & {
      Fixed &f = frames.emplace_back();
      f.view.id = id, f.view.kind = kind, f.link = link, f.in_link = in_link;
      std::snprintf(f.view.name, sizeof f.view.name, "%s", name.c_str());
      return f;
    };
    ecm.Each<components::Link, components::Name>([&](const Entity &id, const auto *, const auto *name) {
      if (topLevelModel(id, ecm) != model) return true;
      add(id, RS_FRAME_LINK, name->Data(), id, Pose3d::Zero);
      const auto *still = ecm.Component<components::Static>(model);
      const auto *inertial = ecm.Component<components::Inertial>(id);
      if (!inertial || (still && still->Data())) return true;
      const auto &m = inertial->Data().MassMatrix();
      // The box with this mass and inertia, which has its own axes.
      Vector3d size;
      gz::math::Quaterniond turn;
      if (!m.EquivalentBox(size, turn)) size = Vector3d::Zero, turn = gz::math::Quaterniond::Identity;
      Fixed &f = add(id, RS_FRAME_MASS, name->Data(), id, inertial->Data().Pose() * Pose3d(Vector3d::Zero, turn));
      f.view.mass = m.Mass();
      Set(size, f.view.size);
      return true;
    });
    ecm.Each<components::Joint, components::Name, components::ParentEntity, components::ChildLinkName, components::JointType, components::Pose>(
        [&](const Entity &id, const auto *, const auto *name, const auto *parent, const auto *child, const auto *type, const auto *pose) {
          if (topLevelModel(id, ecm) != model) return true;
          for (const Entity link : entitiesFromScopedName(child->Data(), ecm, parent->Data())) {
            if (!ecm.Component<components::Link>(link)) continue;
            Fixed &f = add(id, RS_FRAME_JOINT, name->Data(), link, pose->Data());
            const auto *axis = ecm.Component<components::JointAxis>(id);
            if (Vector3d way; type->Data() != sdf::JointType::FIXED && axis && axis->Data().ResolveXyz(way).empty()) Set(way, f.view.axis);
            break;
          }
          return true;
        });
    ecm.Each<components::Sensor, components::Name, components::ParentEntity, components::Pose>(
        [&](const Entity &id, const auto *, const auto *name, const auto *link, const auto *pose) {
          if (topLevelModel(id, ecm) == model && ecm.Component<components::Link>(link->Data())) add(id, RS_FRAME_SENSOR, name->Data(), link->Data(), pose->Data());
          return true;
        });
    ecm.Each<components::Collision, components::Name, components::ParentEntity, components::Pose, components::Geometry>(
        [&](const Entity &id, const auto *, const auto *name, const auto *link, const auto *pose, const auto *geometry) {
          if (topLevelModel(id, ecm) == model && ecm.Component<components::Link>(link->Data()))
            Shape(geometry->Data(), add(id, RS_FRAME_COLLISION, name->Data(), link->Data(), pose->Data()).view);
          return true;
        });
  }
};

Insight::Insight() : impl_(std::make_unique<Impl>()) {}
Insight::~Insight() = default;

void Insight::PreUpdate(EntityComponentManager &ecm) {
  std::lock_guard lock(impl_->mutex);
  if (impl_->wanted || impl_->watching) impl_->Watch(ecm);
}

void Insight::PostUpdate(const EntityComponentManager &ecm) {
  std::lock_guard lock(impl_->mutex);
  if (ecm.HasNewEntities()) impl_->grown = true;  // edits come after our PreUpdate
  if (impl_->watching) impl_->ReadContacts(ecm);
  if (impl_->known != impl_->model || ecm.HasNewEntities() || ecm.HasEntitiesMarkedForRemoval()) impl_->FindFrames(ecm);
  for (Fixed &f : impl_->frames)
    if (ecm.HasEntity(f.link)) f.view.pose = From(worldPose(f.link, ecm) * f.in_link);
}

void Insight::Forget() {
  std::lock_guard lock(impl_->mutex);
  impl_->ours.clear(), impl_->contacts.clear(), impl_->grown = true, impl_->known = 0;
}

void Insight::WatchContacts(bool on) {
  std::lock_guard lock(impl_->mutex);
  impl_->wanted = on;
}

std::vector<rs_contact> Insight::Contacts() const {
  std::lock_guard lock(impl_->mutex);
  return impl_->contacts;
}

std::vector<rs_frame> Insight::Frames(rs_id model) {
  std::lock_guard lock(impl_->mutex);
  impl_->model = model;
  std::vector<rs_frame> out;
  if (impl_->known == model)
    for (const Fixed &f : impl_->frames) out.push_back(f.view);
  return out;
}

}  // namespace robosim

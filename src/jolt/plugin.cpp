// The physics engine "jolt" as gz-physics asks for it. It holds no physics: world.cpp and joints.cpp do.
#include "world.hpp"

#include <Jolt/Physics/StateRecorder.h>

#include <chrono>
#include <cstring>
#include <functional>
#include <gz/common/Console.hh>
#include <gz/math/eigen3/Conversions.hh>
#include <gz/physics/CanWriteData.hh>
#include <gz/physics/ConstructEmpty.hh>
#include <gz/physics/FixedJoint.hh>
#include <gz/physics/ForwardStep.hh>
#include <gz/physics/FrameSemantics.hh>
#include <gz/physics/FreeGroup.hh>
#include <gz/physics/GetBoundingBox.hh>
#include <gz/physics/GetContacts.hh>
#include <gz/physics/GetEntities.hh>
#include <gz/physics/Implements.hh>
#include <gz/physics/Joint.hh>
#include <gz/physics/Link.hh>
#include <gz/physics/Register.hh>
#include <gz/physics/RemoveEntities.hh>
#include <gz/physics/Shape.hh>
#include <gz/physics/World.hh>
#include <gz/physics/heightmap/HeightmapShape.hh>
#include <gz/physics/mesh/MeshShape.hh>
#include <gz/physics/sdf/ConstructCollision.hh>
#include <gz/physics/sdf/ConstructModel.hh>
#include <gz/physics/sdf/ConstructNestedModel.hh>
#include <gz/physics/sdf/ConstructWorld.hh>
#include <sdf/Joint.hh>
#include <sdf/JointAxis.hh>
#include <sdf/Link.hh>
#include <sdf/Model.hh>
#include <sdf/Sensor.hh>
#include <sdf/Surface.hh>
#include <sdf/World.hh>
#include <unordered_map>

namespace robosim::jolt {
namespace gp = gz::physics;
using gp::Identity;
using gz::math::eigen3::convert;

struct EngineFeatures :  // not "Features": gz-physics means something else by this
     gp::FeatureList<
  gp::GetEngineInfo, gp::GetWorldFromEngine, gp::GetModelFromWorld, gp::GetNestedModelFromModel, gp::GetLinkFromModel, gp::GetJointFromModel, gp::GetShapeFromLink,
  gp::RemoveEntities, gp::ConstructEmptyWorldFeature, gp::CollisionFilterMaskFeature, gp::CategoryFilterMaskFeature,
  gp::FindFreeGroupFeature, gp::SetFreeGroupWorldPose, gp::SetFreeGroupWorldVelocity,
  gp::LinkFrameSemantics, gp::ShapeFrameSemantics, gp::JointFrameSemantics, gp::ModelFrameSemantics, gp::FreeGroupFrameSemantics,
  gp::GetBasicJointState, gp::SetBasicJointState, gp::GetBasicJointProperties, gp::SetJointTransformFromParentFeature, gp::AttachFixedJointFeature, gp::DetachJointFeature,
  gp::SetJointVelocityCommandFeature, gp::SetJointPositionLimitsFeature, gp::SetJointVelocityLimitsFeature, gp::SetJointEffortLimitsFeature,
  gp::SetMimicConstraintFeature, gp::GetJointTransmittedWrench, gp::AddLinkExternalForceTorque, gp::Gravity,
  gp::sdf::ConstructSdfWorld, gp::sdf::ConstructSdfModel, gp::sdf::ConstructSdfNestedModel, gp::sdf::ConstructSdfCollision,
  gp::mesh::AttachMeshShapeFeature, gp::heightmap::AttachHeightmapShapeFeature,
  gp::GetShapeBoundingBox, gp::GetLinkBoundingBox, gp::GetModelBoundingBox,
  gp::ForwardStep, gp::GetContactsFromLastStepFeature> {};

namespace {
double Limit(double v) { return v > 1e15 ? INF : v < -1e15 ? -INF : v; }

gz::math::Pose3d Resolve(const sdf::SemanticPose &pose, const std::string &to = "") {
  gz::math::Pose3d out;
  if (!pose.Resolve(out, to).empty()) return pose.RawPose();
  return out;
}

std::pair<float, float> Surface(const sdf::Collision &collision) {
  std::pair<float, float> is{1, 0};
  if (const auto *s = collision.Surface(); s && s->Friction() && s->Friction()->ODE()) is.first = float(std::min(s->Friction()->ODE()->Mu(), 1e6));
  if (const auto e = collision.Element(); e && e->HasElement("surface"))
    if (const auto s = e->FindElement("surface"); s->HasElement("bounce"))
      is.second = s->FindElement("bounce")->Get<float>("restitution_coefficient", 0).first;
  return is;
}

/// What Jolt writes about its contacts: the only place where it tells their forces.
struct Record : JPH::StateRecorder {
  std::vector<char> bytes;
  std::size_t at = 0;
  void WriteBytes(const void *data, std::size_t n) override { bytes.insert(bytes.end(), static_cast<const char *>(data), static_cast<const char *>(data) + n); }
  void ReadBytes(void *data, std::size_t n) override { std::memcpy(data, bytes.data() + at, n), at += n; }
  bool IsEOF() const override { return at >= bytes.size(); }
  bool IsFailed() const override { return false; }
  template <typename T> T Next() {
    T v;
    ReadBytes(&v, sizeof v);
    return v;
  }
};

/// Links that belong together, by fixed joints.
struct Groups {
  std::map<Link *, Link *> up;
  Link *Of(Link *l) { return up.at(l) == l ? l : up[l] = Of(up.at(l)); }
  void Join(Link *a, Link *b) { up[Of(b)] = Of(a); }
};
}  // namespace

class Plugin : public gp::CanWriteRequiredData<Plugin, gp::RequireData<gp::WorldPoses>>,
               public gp::CanWriteExpectedData<Plugin, gp::ExpectData<gp::ChangedWorldPoses>>,
               public virtual gp::Implements3d<EngineFeatures> {
  using Contacts = gp::GetContactsFromLastStepFeature::Implementation<gp::FeaturePolicy3d>;
  struct Where {
    Rigid *rigid;
    Iso offset;
  };
  std::vector<std::shared_ptr<World>> worlds;
  std::unordered_map<std::size_t, std::shared_ptr<Model>> models;
  std::unordered_map<std::size_t, Where> frames;
  std::size_t last = 0;
  const std::string engine = "jolt", none;

  template <typename T> T &As(const Identity &id) const { return *this->ReferenceInterface<T>(id); }
  template <typename T> Identity Give(const std::shared_ptr<T> &p) const { return p ? this->GenerateIdentity(p->id, p) : this->GenerateInvalidId(); }
  template <typename T> static std::shared_ptr<T> Named(const std::vector<std::shared_ptr<T>> &all, const std::string &name) {
    for (auto &p : all)
      if (p->name == name) return p;
    return nullptr;
  }
  template <typename T> static std::shared_ptr<T> At(const std::vector<std::shared_ptr<T>> &all, std::size_t i) { return i < all.size() ? all[i] : nullptr; }
  template <typename T> static std::size_t Index(const std::vector<std::shared_ptr<T>> &all, std::size_t id) {
    for (std::size_t i = 0; i < all.size(); ++i)
      if (all[i]->id == id) return i;
    return all.size();
  }
  template <typename T> static std::shared_ptr<T> Shared(const std::vector<std::shared_ptr<T>> &all, const T *p) {
    for (auto &q : all)
      if (q.get() == p) return q;
    return nullptr;
  }
  static const std::vector<std::shared_ptr<Model>> &Beside(const Model &m) { return m.parent ? m.parent->models : m.world->models; }

 public:
  Identity InitiateEngine(std::size_t) override { return this->GenerateIdentity(0); }

  // ----- what there is -----
  const std::string &GetEngineName(const Identity &) const override { return engine; }
  std::size_t GetEngineIndex(const Identity &) const override { return 0; }
  std::size_t GetWorldCount(const Identity &) const override { return worlds.size(); }
  Identity GetWorld(const Identity &, std::size_t i) const override { return Give(At(worlds, i)); }
  Identity GetWorld(const Identity &, const std::string &n) const override { return Give(Named(worlds, n)); }
  const std::string &GetWorldName(const Identity &w) const override { return As<World>(w).name; }
  std::size_t GetWorldIndex(const Identity &w) const override { return Index(worlds, w); }
  Identity GetEngineOfWorld(const Identity &) const override { return this->GenerateIdentity(0); }

  std::size_t GetModelCount(const Identity &w) const override { return As<World>(w).models.size(); }
  Identity GetModel(const Identity &w, std::size_t i) const override { return Give(At(As<World>(w).models, i)); }
  Identity GetModel(const Identity &w, const std::string &n) const override { return Give(Named(As<World>(w).models, n)); }
  const std::string &GetModelName(const Identity &m) const override { return As<Model>(m).name; }
  std::size_t GetModelIndex(const Identity &m) const override { return Index(Beside(As<Model>(m)), m); }
  Identity GetWorldOfModel(const Identity &m) const override { return Give(Shared(worlds, As<Model>(m).world)); }
  std::size_t GetNestedModelCount(const Identity &m) const override { return As<Model>(m).models.size(); }
  Identity GetNestedModel(const Identity &m, std::size_t i) const override { return Give(At(As<Model>(m).models, i)); }
  Identity GetNestedModel(const Identity &m, const std::string &n) const override { return Give(Named(As<Model>(m).models, n)); }

  std::size_t GetLinkCount(const Identity &m) const override { return As<Model>(m).links.size(); }
  Identity GetLink(const Identity &m, std::size_t i) const override { return Give(At(As<Model>(m).links, i)); }
  Identity GetLink(const Identity &m, const std::string &n) const override { return Give(Named(As<Model>(m).links, n)); }
  const std::string &GetLinkName(const Identity &l) const override { return As<Link>(l).name; }
  std::size_t GetLinkIndex(const Identity &l) const override { return Index(As<Link>(l).model->links, l); }
  Identity GetModelOfLink(const Identity &l) const override { return Give(models.at(As<Link>(l).model->id)); }

  std::size_t GetJointCount(const Identity &m) const override { return As<Model>(m).joints.size(); }
  Identity GetJoint(const Identity &m, std::size_t i) const override { return Give(At(As<Model>(m).joints, i)); }
  Identity GetJoint(const Identity &m, const std::string &n) const override { return Give(Named(As<Model>(m).joints, n)); }
  const std::string &GetJointName(const Identity &j) const override { return As<Joint>(j).name; }
  std::size_t GetJointIndex(const Identity &j) const override { return Index(As<Joint>(j).model->joints, j); }
  Identity GetModelOfJoint(const Identity &j) const override { return Give(models.at(As<Joint>(j).model->id)); }

  std::size_t GetShapeCount(const Identity &l) const override { return As<Link>(l).shapes.size(); }
  Identity GetShape(const Identity &l, std::size_t i) const override { return Give(At(As<Link>(l).shapes, i)); }
  Identity GetShape(const Identity &l, const std::string &n) const override { return Give(Named(As<Link>(l).shapes, n)); }
  const std::string &GetShapeName(const Identity &s) const override { return As<Shape>(s).name; }
  std::size_t GetShapeIndex(const Identity &s) const override { return Index(As<Shape>(s).link->shapes, s); }
  Identity GetLinkOfShape(const Identity &s) const override {
    auto *l = As<Shape>(s).link;
    return Give(Shared(l->model->links, l));
  }

  void SetCollisionFilterMask(const Identity &s, uint16_t m) override { As<Shape>(s).collide = m; }
  uint16_t GetCollisionFilterMask(const Identity &s) const override { return As<Shape>(s).collide; }
  void RemoveCollisionFilterMask(const Identity &s) override { As<Shape>(s).collide = 0xffff; }
  void SetCategoryFilterMask(const Identity &s, uint16_t m) override { As<Shape>(s).category = m; }
  uint16_t GetCategoryFilterMask(const Identity &s) const override { return As<Shape>(s).category.value_or(As<Shape>(s).collide); }
  void RemoveCategoryFilterMask(const Identity &s) override { As<Shape>(s).category.reset(); }

  // ----- to build -----
  Identity ConstructEmptyWorld(const Identity &, const std::string &name) override {
    auto w = std::make_shared<World>(name);
    w->id = ++last;
    w->SetGravity(w->gravity);
    worlds.push_back(w);
    return Give(w);
  }
  Identity ConstructSdfWorld(const Identity &e, const sdf::World &from) override {
    const auto id = ConstructEmptyWorld(e, from.Name());
    As<World>(id).SetGravity(convert(from.Gravity()));
    for (std::size_t i = 0; i < from.ModelCount(); ++i) Build(As<World>(id), nullptr, *from.ModelByIndex(i));
    return id;
  }
  Identity ConstructSdfModel(const Identity &w, const sdf::Model &from) override { return Give(Build(As<World>(w), nullptr, from)); }
  Identity ConstructSdfNestedModel(const Identity &m, const sdf::Model &from) override { return Give(Build(*As<Model>(m).world, &As<Model>(m), from)); }

  Identity ConstructSdfCollision(const Identity &l, const sdf::Collision &from) override { return Give(Collision(As<Link>(l), from)); }
  Identity AttachMeshShape(const Identity &l, const std::string &name, const gz::common::Mesh &mesh, const Iso &pose, const V3 &scale) override {
    return Give(Shaped(As<Link>(l), name, pose, [&](Shape &s) { return AddMesh(s, mesh, scale, As<Link>(l).rigid->fixed); }));
  }
  Identity AttachHeightmapShape(const Identity &l, const std::string &name, const gz::common::HeightmapData &data, const Iso &pose, const V3 &size, int sub) override {
    return Give(Shaped(As<Link>(l), name, pose, [&](Shape &s) {
      if (!As<Link>(l).rigid->fixed) gzerr << "Height map [" << name << "] is not on a static model." << std::endl;
      return As<Link>(l).rigid->fixed && AddHeightmap(s, data, size, sub);
    }));
  }
  Identity CastToHeightmapShape(const Identity &) const override { return this->GenerateInvalidId(); }
  Identity CastToMeshShape(const Identity &) const override { return this->GenerateInvalidId(); }

 private:
  std::shared_ptr<Shape> Shaped(Link &link, const std::string &name, const Iso &pose, const std::function<bool(Shape &)> &fill) {
    auto s = std::make_shared<Shape>();
    s->id = ++last, s->name = name, s->link = &link, s->pose = pose;
    if (const auto surface = link.surfaces.find(name); surface != link.surfaces.end()) std::tie(s->mu, s->restitution) = surface->second;
    if (!fill(*s)) return nullptr;
    link.shapes.push_back(s);
    link.rigid->changed = true;
    frames[s->id] = {link.rigid, link.inRigid * pose};
    return s;
  }
  std::shared_ptr<Shape> Collision(Link &link, const sdf::Collision &from) {
    link.surfaces[from.Name()] = Surface(from);
    return Shaped(link, from.Name(), convert(Resolve(from.SemanticPose())), [&](Shape &s) { return from.Geom() && AddGeometry(s, *from.Geom(), link.rigid->fixed); });
  }

  struct Plan {
    std::vector<std::pair<Link *, const sdf::Link *>> links;
    std::vector<std::pair<Joint *, const sdf::Joint *>> joints;
    std::map<Link *, Iso> at;  ///< in the world
  };

  std::shared_ptr<Model> Outline(World &w, Model *parent, const sdf::Model &from, Plan &plan) {
    auto m = std::make_shared<Model>();
    m->id = ++last, m->name = from.Name(), m->world = &w, m->parent = parent;
    m->isStatic = from.Static() || (parent && parent->isStatic);
    m->selfCollide = from.SelfCollide();
    m->initial = (parent ? parent->initial : Iso(Iso::Identity())) * convert(Resolve(from.SemanticPose()));
    models[m->id] = m;
    for (std::size_t i = 0; i < from.LinkCount(); ++i) {
      const auto *l = from.LinkByIndex(i);
      auto link = std::make_shared<Link>();
      link->id = ++last, link->name = l->Name(), link->model = m.get();
      m->links.push_back(link);
      plan.links.emplace_back(link.get(), l);
      plan.at[link.get()] = m->initial * convert(Resolve(l->SemanticPose()));
    }
    for (std::size_t i = 0; i < from.ModelCount(); ++i) m->models.push_back(Outline(w, m.get(), *from.ModelByIndex(i), plan));
    m->canonical = !m->links.empty() ? m->links[0].get() : !m->models.empty() ? m->models[0]->canonical : nullptr;
    for (std::size_t i = 0; i < from.JointCount(); ++i) {
      const auto *j = from.JointByIndex(i);
      std::string child, above;
      if (!j->ResolveChildLink(child).empty()) child = j->ChildName();
      if (!j->ResolveParentLink(above).empty()) above = j->ParentName();
      auto joint = std::make_shared<Joint>();
      joint->id = ++last, joint->name = j->Name(), joint->model = m.get();
      joint->childLink = m->FindLink(child);
      joint->parentLink = above == "world" ? nullptr : m->FindLink(above);
      if (!joint->childLink || (above != "world" && !joint->parentLink)) {
        gzerr << "Joint [" << j->Name() << "] of model [" << m->name << "]: no link [" << (joint->childLink ? above : child) << "]" << std::endl;
        continue;
      }
      m->joints.push_back(joint);
      plan.joints.emplace_back(joint.get(), j);
    }
    return m;
  }

  void Axes(Joint &j, const sdf::Joint &from) {
    using T = sdf::JointType;
    int n = 1;
    switch (from.Type()) {
      case T::FIXED: n = 0; break;
      case T::REVOLUTE:
      case T::CONTINUOUS: j.kind = Kind::Hinge; break;
      case T::PRISMATIC: j.kind = Kind::Slider; break;
      case T::BALL: j.kind = Kind::Ball, n = 3; break;
      case T::UNIVERSAL:
      case T::REVOLUTE2: j.kind = Kind::Universal, n = 2; break;
      default: gzerr << "Joint [" << from.Name() << "]: jolt has no joint of this type, it is held fixed." << std::endl; n = 0;
    }
    j.axes.resize(n);
    for (int i = 0; i < n && j.kind != Kind::Ball; ++i) {
      const auto *a = from.Axis(i);
      if (!a) continue;
      auto &to = j.axes[i];
      gz::math::Vector3d axis;
      if (!a->ResolveXyz(axis).empty()) axis = a->Xyz();
      to.axis = V3(axis.X(), axis.Y(), axis.Z()).normalized();
      to.lower = Limit(a->Lower()), to.upper = Limit(a->Upper());
      if (from.Type() == T::CONTINUOUS) to.lower = -INF, to.upper = INF;
      if (a->Effort() >= 0) to.effort = Limit(a->Effort());
      if (a->MaxVelocity() >= 0) to.fastest = Limit(a->MaxVelocity()), to.slowest = -to.fastest;
      to.damping = a->Damping(), to.friction = a->Friction(), to.stiffness = a->SpringStiffness(), to.rest = a->SpringReference();
    }
  }

  /// A joint whose force and torque somebody measures stays one, though it is fixed.
  static bool Measured(const sdf::Joint &j) {
    for (std::size_t i = 0; i < j.SensorCount(); ++i)
      if (j.SensorByIndex(i)->Type() == sdf::SensorType::FORCE_TORQUE) return true;
    return false;
  }

  std::shared_ptr<Model> Build(World &w, Model *parent, const sdf::Model &from) {
    Plan plan;
    auto model = Outline(w, parent, from, plan);
    (parent ? parent->models : w.models).push_back(model);
    Model &top = *model->Top();

    Groups groups;
    for (auto &[link, _] : plan.links) groups.up[link] = link;
    std::set<Link *> still;
    std::map<Model *, Link *> stands;
    for (auto &[link, _] : plan.links)
      if (link->model->isStatic) {
        still.insert(link);
        groups.Join(stands.try_emplace(link->model, link).first->second, link);
      }
    for (auto &[j, s] : plan.joints) {
      Axes(*j, *s);
      if (j->kind != Kind::Fixed || Measured(*s)) continue;
      if (!j->parentLink) still.insert(j->childLink);
      else if (groups.up.count(j->parentLink)) groups.Join(j->parentLink, j->childLink);
    }

    struct Body {
      Rigid *rigid;
      Iso at;
      double mass = 0, falling = 0;
      std::vector<gz::math::Inertiald> parts;
    };
    std::map<Link *, Body> bodies;
    for (auto &[link, s] : plan.links) {
      auto &b = bodies[groups.Of(link)];
      if (b.parts.empty()) {
        top.rigids.push_back(std::make_unique<Rigid>());
        b.rigid = top.rigids.back().get();
        b.at = plan.at[link];
      }
      b.rigid->links.push_back(link);
      b.rigid->fixed |= still.count(link) > 0;
      link->rigid = b.rigid;
      link->inRigid = b.at.inverse() * plan.at[link];
      frames[link->id] = {b.rigid, link->inRigid};
      auto inertial = s->Inertial();
      inertial.SetPose(gz::math::eigen3::convert(link->inRigid) * inertial.Pose());
      b.parts.push_back(inertial);
      const double mass = inertial.MassMatrix().Mass();
      b.mass += mass;
      b.falling += s->EnableGravity() ? mass : 0;
      const V3 centre = convert(inertial.Pose().Pos());
      b.rigid->com += mass * centre;
    }
    for (auto &[_, b] : bodies) {
      b.rigid->com = b.rigid->fixed || b.mass <= 0 ? V3(V3::Zero()) : V3(b.rigid->com / b.mass);
      Eigen::Matrix3d inertia = Eigen::Matrix3d::Zero();
      for (auto &p : b.parts) {
        const V3 r = convert(p.Pose().Pos()) - b.rigid->com;
        const Eigen::Matrix3d own = convert(p.Moi());
        inertia += own + p.MassMatrix().Mass() * (r.squaredNorm() * Eigen::Matrix3d::Identity() - r * r.transpose());
      }
      w.AddBody(*b.rigid, b.at, b.mass, inertia, b.mass > 0 ? float(b.falling / b.mass) : 1, top);
    }
    model->EachModel([&](Model &m) {
      if (!m.canonical) return;
      m.inCanonical = plan.at[m.canonical].inverse() * m.initial;
      frames[m.id] = {m.canonical->rigid, m.canonical->inRigid * m.inCanonical};
    });
    for (auto &[link, s] : plan.links)
      for (std::size_t i = 0; i < s->CollisionCount(); ++i) Collision(*link, *s->CollisionByIndex(i));
    for (auto &[j, s] : plan.joints) {
      const Iso at = plan.at[j->childLink] * convert(Resolve(s->SemanticPose(), s->ChildName()));
      j->child = j->childLink->rigid;
      j->parent = j->parentLink ? j->parentLink->rigid : nullptr;
      j->inChild = j->child->Pose().inverse() * at;
      j->inParent = j->parent ? j->parent->Pose().inverse() * at : at;
      Connect(*j);
      for (std::size_t i = 0; i < j->axes.size() && j->kind != Kind::Ball; ++i)
        if (const auto *axis = s->Axis(unsigned(i)))
          if (const auto mimic = axis->Mimic())
            if (auto leader = Named(j->model->joints, mimic->Joint()))
              j->axes[i].mimic = {leader, mimic->Axis() == "axis2" ? 1u : 0u, mimic->Multiplier(), mimic->Offset(), mimic->Reference()};
    }
    return model;
  }

  void Connect(Joint &j) {
    frames[j.id] = {j.child, j.inChild};
    if (j.parent == j.child) return;
    j.child->joints.push_back(&j);
    if (j.parent) j.parent->joints.push_back(&j);
    j.Create();
  }
  void Disconnect(Joint &j) {
    j.Remove();
    for (auto *r : {j.parent, j.child})
      if (r) r->joints.erase(std::remove(r->joints.begin(), r->joints.end(), &j), r->joints.end());
    frames.erase(j.id);
    if (!j.attached) return;
    if (j.parentLink) Apart(j, -1);
    auto &all = j.child->world->attached;
    all.erase(std::remove_if(all.begin(), all.end(), [&](auto &p) { return p.get() == &j; }), all.end());
  }
  /// Models that a joint holds together do not push each other away.
  static void Apart(Joint &j, int by) {
    auto a = Group::Of(*j.parentLink->model->Top()), b = Group::Of(*j.childLink->model->Top());
    if (a > b) std::swap(a, b);
    auto &all = j.child->world->apart;
    if ((all[{a, b}] += by) <= 0) all.erase({a, b});
  }

  bool Remove(const std::shared_ptr<Model> &model) {
    if (!model || !models.count(model->id)) return false;
    World &w = *model->world;
    Model &top = *model->Top();
    std::set<Rigid *> touched;
    model->EachModel([&](Model &m) {
      for (auto &j : m.joints) Disconnect(*j);
      for (auto &l : m.links) {
        while (!l->rigid->joints.empty()) Disconnect(*l->rigid->joints.back());
        auto &of = l->rigid->links;
        of.erase(std::remove(of.begin(), of.end(), l.get()), of.end());
        l->rigid->changed = true;
        touched.insert(l->rigid);
        for (auto &s : l->shapes) frames.erase(s->id);
        frames.erase(l->id);
      }
      frames.erase(m.id);
      models.erase(m.id);
    });
    for (auto *r : touched) {
      if (!r->links.empty()) continue;  // held fixed by what stays
      w.RemoveBody(*r);
      top.rigids.erase(std::remove_if(top.rigids.begin(), top.rigids.end(), [&](auto &p) { return p.get() == r; }), top.rigids.end());
    }
    auto &beside = model->parent ? model->parent->models : w.models;
    beside.erase(std::remove(beside.begin(), beside.end(), model), beside.end());
    return true;
  }

 public:
  bool RemoveModelByIndex(const Identity &w, std::size_t i) override { return Remove(At(As<World>(w).models, i)); }
  bool RemoveModelByName(const Identity &w, const std::string &n) override { return Remove(Named(As<World>(w).models, n)); }
  bool RemoveModel(const Identity &m) override {
    const auto it = models.find(m);
    return it != models.end() && Remove(std::shared_ptr<Model>(it->second));
  }
  bool ModelRemoved(const Identity &m) const override { return !models.count(m); }
  bool RemoveNestedModelByIndex(const Identity &m, std::size_t i) override { return Remove(At(As<Model>(m).models, i)); }
  bool RemoveNestedModelByName(const Identity &m, const std::string &n) override { return Remove(Named(As<Model>(m).models, n)); }

  // ----- where things are -----
  gp::FrameData3d FrameDataRelativeToWorld(const gp::FrameID &id) const override {
    gp::FrameData3d data;
    const auto it = frames.find(id.ID());
    if (it == frames.end()) {
      gzerr << "jolt: no frame " << id.ID() << std::endl;
      return data;
    }
    const auto &r = *it->second.rigid;
    data.pose = r.Pose() * it->second.offset;
    if (r.fixed) return data;
    const V3 at = data.pose.translation(), arm = at - r.Centre(), w = r.AngularVelocity();
    data.linearVelocity = r.LinearVelocity(at);
    data.angularVelocity = w;
    data.linearAcceleration = r.acc + r.angularAcc.cross(arm) + w.cross(w.cross(arm));
    data.angularAcceleration = r.angularAcc;
    return data;
  }
  gp::AlignedBox3d GetShapeAxisAlignedBoundingBox(const Identity &s) const override { return As<Shape>(s).box; }

  // A free group is known by its first link.
  Identity FindFreeGroupForModel(const Identity &m) const override {
    auto &model = As<Model>(m);
    if (!model.canonical) return this->GenerateInvalidId();
    if (!model.isStatic)
      for (auto *r : model.world->Together(model)) {
        if (r->fixed) return this->GenerateInvalidId();
        for (auto *j : r->joints)
          if (!j->attached && (!j->parent || j->parent->fixed || j->child->fixed)) return this->GenerateInvalidId();
      }
    return Give(Shared(model.canonical->model->links, model.canonical));
  }
  Identity FindFreeGroupForLink(const Identity &l) const override { return FindFreeGroupForModel(Give(models.at(As<Link>(l).model->Top()->id))); }
  Identity GetFreeGroupRootLink(const Identity &g) const override { return g; }
  void SetFreeGroupWorldPose(const Identity &g, const Iso &pose) override {
    auto &root = As<Link>(g);
    const Iso by = pose * (root.rigid->Pose() * root.inRigid).inverse();
    for (auto *r : Of(root)) r->Move(by);
  }
  void SetFreeGroupWorldLinearVelocity(const Identity &g, const V3 &v) override {
    auto &root = As<Link>(g);
    const V3 by = v - root.rigid->LinearVelocity((root.rigid->Pose() * root.inRigid).translation());
    for (auto *r : Of(root)) r->SetVelocity(r->LinearVelocity(r->Centre()) + by, r->AngularVelocity());
  }
  void SetFreeGroupWorldAngularVelocity(const Identity &g, const V3 &w) override {
    auto &root = As<Link>(g);
    const V3 by = w - root.rigid->AngularVelocity(), at = (root.rigid->Pose() * root.inRigid).translation();
    for (auto *r : Of(root)) r->SetVelocity(r->LinearVelocity(r->Centre()) + by.cross(r->Centre() - at), r->AngularVelocity() + by);
  }

 private:
  std::vector<Rigid *> Of(Link &root) { return root.rigid->world->Together(*root.model->Top()); }

 public:
  // ----- joints -----
  double GetJointPosition(const Identity &j, std::size_t i) const override { return Dof(j, i) ? As<Joint>(j).axes[i].position : NAN; }
  double GetJointVelocity(const Identity &j, std::size_t i) const override { return Dof(j, i) ? As<Joint>(j).axes[i].velocity : NAN; }
  double GetJointAcceleration(const Identity &j, std::size_t i) const override { return Dof(j, i) ? As<Joint>(j).axes[i].acceleration : NAN; }
  double GetJointForce(const Identity &j, std::size_t i) const override {
    if (!Dof(j, i)) return NAN;
    const auto &a = As<Joint>(j).axes[i];
    return a.force != 0 ? a.force : a.applied;
  }
  Iso GetJointTransform(const Identity &j) const override { return As<Joint>(j).ParentFrame().inverse() * As<Joint>(j).ChildFrame(); }
  void SetJointPosition(const Identity &j, std::size_t i, double v) override { if (Dof(j, i)) As<Joint>(j).SetPosition(i, v); }
  void SetJointVelocity(const Identity &j, std::size_t i, double v) override { if (Dof(j, i)) As<Joint>(j).SetVelocity(i, v); }
  void SetJointAcceleration(const Identity &, std::size_t, double) override {}  // it follows from the forces
  void SetJointForce(const Identity &j, std::size_t i, double v) override {
    if (!Dof(j, i) || !std::isfinite(v)) return;
    auto &a = As<Joint>(j).axes[i];
    a.force = v;
    a.wanted.reset();
  }
  void SetJointVelocityCommand(const Identity &j, std::size_t i, double v) override {
    if (!Dof(j, i) || !std::isfinite(v)) return;
    auto &a = As<Joint>(j).axes[i];
    a.wanted = std::max(a.slowest, std::min(a.fastest, v));
  }
  std::size_t GetJointDegreesOfFreedom(const Identity &j) const override { return As<Joint>(j).axes.size(); }
  Iso GetJointTransformFromParent(const Identity &j) const override {
    const auto &joint = As<Joint>(j);
    return joint.parentLink ? joint.parentLink->inRigid.inverse() * joint.inParent : joint.inParent;
  }
  Iso GetJointTransformToChild(const Identity &j) const override { return As<Joint>(j).inChild.inverse() * As<Joint>(j).childLink->inRigid; }
  void SetJointMinPosition(const Identity &j, std::size_t i, double v) override { if (Dof(j, i)) Limits(As<Joint>(j), As<Joint>(j).axes[i].lower, v); }
  void SetJointMaxPosition(const Identity &j, std::size_t i, double v) override { if (Dof(j, i)) Limits(As<Joint>(j), As<Joint>(j).axes[i].upper, v); }
  void SetJointMinVelocity(const Identity &j, std::size_t i, double v) override { if (Dof(j, i)) As<Joint>(j).axes[i].slowest = Limit(v); }
  void SetJointMaxVelocity(const Identity &j, std::size_t i, double v) override { if (Dof(j, i)) As<Joint>(j).axes[i].fastest = Limit(v); }
  void SetJointMinEffort(const Identity &j, std::size_t i, double v) override { if (Dof(j, i)) As<Joint>(j).axes[i].effort = std::abs(Limit(v)); }
  void SetJointMaxEffort(const Identity &j, std::size_t i, double v) override { if (Dof(j, i)) As<Joint>(j).axes[i].effort = std::abs(Limit(v)); }
  bool SetJointMimicConstraint(const Identity &j, std::size_t i, const gp::BaseJoint3dPtr &leader, std::size_t dof, double multiplier, double offset, double reference) override {
    if (!Dof(j, i) || !leader) return false;
    const auto &of = As<Joint>(leader->FullIdentity());
    auto shared = Shared(of.model->joints, &of);
    if (!shared || dof >= of.axes.size()) return false;
    As<Joint>(j).axes[i].mimic = {shared, dof, multiplier, offset, reference};
    return true;
  }
  gp::Wrench3d GetJointTransmittedWrenchInJointFrame(const Identity &j) const override {
    gp::Wrench3d w;
    V3 force, torque;
    As<Joint>(j).Wrench(force, torque);
    w.force = force, w.torque = torque;
    return w;
  }

  Identity CastToFixedJoint(const Identity &j) const override { return As<Joint>(j).kind == Kind::Fixed ? j : this->GenerateInvalidId(); }
  Identity AttachFixedJoint(const Identity &child, const gp::BaseLink3dPtr &parent, const std::string &name) override {
    auto j = std::make_shared<Joint>();
    j->id = ++last, j->name = name, j->attached = true;
    j->childLink = &As<Link>(child), j->child = j->childLink->rigid, j->model = j->childLink->model;
    if (parent) j->parentLink = &As<Link>(parent->FullIdentity()), j->parent = j->parentLink->rigid;
    j->inChild = j->childLink->inRigid;
    j->inParent = j->parent ? Iso(j->parent->Pose().inverse() * j->ChildFrame()) : j->ChildFrame();
    j->child->world->attached.push_back(j);
    if (j->parentLink) Apart(*j, 1);
    Connect(*j);
    return Give(j);
  }
  void SetJointTransformFromParent(const Identity &id, const Iso &pose) override {
    auto &j = As<Joint>(id);
    j.Remove();
    j.inParent = j.parentLink ? Iso(j.parentLink->inRigid * pose) : pose;
    j.Create();
  }
  void DetachJoint(const Identity &id) override {
    if (!frames.count(id)) return;
    Disconnect(As<Joint>(id));
  }

 private:
  bool Dof(const Identity &j, std::size_t i) const { return i < As<Joint>(j).axes.size(); }
  static void Limits(Joint &j, double &which, double value) {
    which = Limit(value);
    j.Remove();  // its zero may have to be another one
    j.Create();
  }

 public:
  // ----- forces -----
  void AddLinkExternalForceInWorld(const Identity &l, const V3 &force, const V3 &at) override {
    auto &r = *As<Link>(l).rigid;
    if (!r.fixed) r.body->AddForce(vec(force), rvec(at));
  }
  void AddLinkExternalTorqueInWorld(const Identity &l, const V3 &torque) override {
    auto &r = *As<Link>(l).rigid;
    if (!r.fixed) r.body->AddTorque(vec(torque));
  }
  void SetWorldGravity(const Identity &w, const V3 &g) override { As<World>(w).SetGravity(g); }
  V3 GetWorldGravity(const Identity &w) const override { return As<World>(w).gravity; }

  // ----- to run -----
  void WorldForwardStep(const Identity &w, gp::ForwardStep::Output &out, gp::ForwardStep::State &, const gp::ForwardStep::Input &in) override {
    double dt = 0.001;
    if (const auto *asked = in.Query<std::chrono::steady_clock::duration>()) dt = std::chrono::duration<double>(*asked).count();
    As<World>(w).Step(dt);
    this->WriteRequiredData(out);
    Write(out.Get<gp::ChangedWorldPoses>());
  }
  template <typename F> void EachLink(F &&f) const {
    for (auto &w : worlds)
      for (auto &top : w->models)
        for (auto &r : top->rigids) {
          const Iso pose = r->Pose();
          for (auto *l : r->links) f(*l, gz::math::eigen3::convert(Iso(pose * l->inRigid)));
        }
  }
  void Write(gp::WorldPoses &poses) const {
    poses.entries.clear();
    EachLink([&](Link &l, const gz::math::Pose3d &pose) { poses.entries.push_back({pose, l.id}); });
  }
  void Write(gp::ChangedWorldPoses &poses) const {
    poses.entries.clear();
    EachLink([&](Link &l, const gz::math::Pose3d &pose) {
      if (l.sent && l.sent->Pos().Equal(pose.Pos(), 1e-6) && l.sent->Rot().Equal(pose.Rot(), 1e-6)) return;
      l.sent = pose;
      poses.entries.push_back({pose, l.id});
    });
  }

  std::vector<Contacts::ContactInternal> GetContactsFromLastStep(const Identity &id) const override {
    std::vector<Contacts::ContactInternal> all;
    auto &w = As<World>(id);
    if (w.dt <= 0) return all;
    Record r;
    w.system->SaveState(r, JPH::EStateRecorderState::Contacts);
    r.Next<JPH::EStateRecorderState>();
    const auto &bodies = w.system->GetBodyLockInterfaceNoLock();
    for (auto pairs = r.Next<JPH::uint32>(); pairs > 0; --pairs) {
      r.Next<JPH::BodyPair>(), r.Next<JPH::Float3>(), r.Next<JPH::Float3>();
      for (auto manifolds = r.Next<JPH::uint32>(); manifolds > 0; --manifolds) {
        const auto key = r.Next<JPH::SubShapeIDPair>();
        const auto count = r.Next<JPH::uint16>();
        const JPH::Vec3 inTwo(r.Next<JPH::Float3>());
        const float rub[2] = {r.Next<float>(), r.Next<float>()};
        r.Next<float>();
        const auto *one = bodies.TryGetBody(key.GetBody1ID()), *two = bodies.TryGetBody(key.GetBody2ID());
        struct Point {
          JPH::Float3 on1, on2;
          float push;
        };
        std::vector<Point> points(count);
        float sum = 0;
        for (auto &p : points) p = r.Next<Point>(), sum += p.push;
        if (!one || !two) continue;
        const auto *a = reinterpret_cast<const Shape *>(one->GetShape()->GetSubShapeUserData(key.GetSubShapeID1()));
        const auto *b = reinterpret_cast<const Shape *>(two->GetShape()->GetSubShapeUserData(key.GetSubShapeID2()));
        if (!a || !b) continue;
        const JPH::Vec3 normal = two->GetRotation() * inTwo, side = normal.GetNormalizedPerpendicular();
        const V3 friction = vec(side * rub[0] + normal.Cross(side) * rub[1]);
        for (const auto &p : points) {
          const auto p1 = one->GetCenterOfMassTransform() * JPH::Vec3(p.on1), p2 = two->GetCenterOfMassTransform() * JPH::Vec3(p.on2);
          const double depth = JPH::Vec3(p1 - p2).Dot(normal);
          if (p.push <= 0 && depth < -1e-3) continue;  // near, but not touching
          gp::CompositeData extra;
          auto &more = extra.Get<Contacts::ExtraContactData>();
          // What the first one feels; Jolt's normal goes from the first to the second.
          more.normal = -vec(normal);
          more.force = -(vec(normal) * p.push + (sum > 0 ? V3(friction * (p.push / sum)) : V3(V3::Zero()))) / w.dt;
          more.depth = depth;
          const auto middle = p1 + 0.5f * JPH::Vec3(p2 - p1);
          all.push_back({Give(Shared(a->link->shapes, a)), Give(Shared(b->link->shapes, b)), V3(middle.GetX(), middle.GetY(), middle.GetZ()), extra});
        }
      }
    }
    return all;
  }
};

GZ_PHYSICS_ADD_PLUGIN(Plugin, gp::FeaturePolicy3d, EngineFeatures)
}  // namespace robosim::jolt

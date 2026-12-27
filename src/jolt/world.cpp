#include "world.hpp"

#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/EmptyShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/RegisterTypes.h>

#include <algorithm>
#include <gz/common/Console.hh>
#include <mutex>
#include <thread>

namespace robosim::jolt {
namespace {
constexpr JPH::ObjectLayer FIXED = 0, MOVING = 1;

const Shape &ShapeOf(const JPH::Body &body, const JPH::SubShapeID &part) {
  return *reinterpret_cast<const Shape *>(body.GetShape()->GetSubShapeUserData(part));
}

struct Groups : JPH::GroupFilter {
  explicit Groups(const World &w) : world(w) {}
  /// Group: the model and whether its links meet each other; sub group: the body.
  bool CanCollide(const JPH::CollisionGroup &a, const JPH::CollisionGroup &b) const override {
    if (a.GetGroupID() != b.GetGroupID())
      return world.apart.empty() || !world.apart.count(std::minmax(a.GetGroupID(), b.GetGroupID()));
    const auto *one = reinterpret_cast<const Rigid *>(bodies.at(a.GetSubGroupID()));
    const auto *two = reinterpret_cast<const Rigid *>(bodies.at(b.GetSubGroupID()));
    if (!one->links[0]->model->selfCollide || !two->links[0]->model->selfCollide) return false;
    return std::none_of(one->joints.begin(), one->joints.end(), [&](const Joint *j) { return j->parent == two || j->child == two; });
  }
  const World &world;
  std::map<JPH::uint32, const Rigid *> bodies;
  JPH::uint32 next = 0;
};

void Start() {
  static std::once_flag once;
  std::call_once(once, [] {
    JPH::RegisterDefaultAllocator();
    JPH::Factory::sInstance = new JPH::Factory();
    JPH::RegisterTypes();
  });
}
}  // namespace

struct World::Filters : JPH::BroadPhaseLayerInterface, JPH::ObjectVsBroadPhaseLayerFilter, JPH::ObjectLayerPairFilter, JPH::SimShapeFilter {
  explicit Filters(const World &w) : groups(new Groups(w)) {}
  JPH::uint GetNumBroadPhaseLayers() const override { return 2; }
  JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer l) const override { return JPH::BroadPhaseLayer(JPH::BroadPhaseLayer::Type(l)); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
  const char *GetBroadPhaseLayerName(JPH::BroadPhaseLayer) const override { return ""; }
#endif
  bool ShouldCollide(JPH::ObjectLayer a, JPH::BroadPhaseLayer b) const override { return a == MOVING || b == JPH::BroadPhaseLayer(MOVING); }
  bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override { return a == MOVING || b == MOVING; }
  bool ShouldCollide(const JPH::Body &, const JPH::Shape *s1, const JPH::SubShapeID &, const JPH::Body &, const JPH::Shape *s2, const JPH::SubShapeID &) const override {
    const auto *a = reinterpret_cast<const Shape *>(s1->GetUserData()), *b = reinterpret_cast<const Shape *>(s2->GetUserData());
    if (!a || !b) return true;  // a group of shapes
    return (a->category.value_or(a->collide) & b->collide) || (b->category.value_or(b->collide) & a->collide);
  }
  JPH::Ref<Groups> groups;
};

// ----- Rigid -----
Iso Rigid::Pose() const {
  Iso pose = Iso::Identity();
  pose.linear() = quat(body->GetRotation()).toRotationMatrix();
  pose.translation() = Centre() - pose.linear() * com;
  return pose;
}
V3 Rigid::Centre() const {
  const auto p = body->GetCenterOfMassPosition();
  return {p.GetX(), p.GetY(), p.GetZ()};
}
V3 Rigid::AngularVelocity() const { return fixed ? V3(V3::Zero()) : vec(body->GetAngularVelocity()); }
V3 Rigid::LinearVelocity(const V3 &point) const {
  if (fixed) return V3::Zero();
  return vec(body->GetLinearVelocity()) + AngularVelocity().cross(point - Centre());
}
void Rigid::SetVelocity(const V3 &linear, const V3 &angular) {
  if (fixed) return;
  body->SetLinearVelocity(vec(linear));
  body->SetAngularVelocity(vec(angular));
}
void Rigid::Move(const Iso &by) {
  const Iso to = by * Pose();
  const V3 v = by.linear() * vec(fixed ? JPH::Vec3::sZero() : body->GetLinearVelocity()), w = by.linear() * AngularVelocity();
  world->system->GetBodyInterfaceNoLock().SetPositionAndRotation(body->GetID(), rvec(to.translation()), quat(Eigen::Quaterniond(to.linear())), JPH::EActivation::DontActivate);
  SetVelocity(v, w);
}

// ----- Model -----
Link *Model::FindLink(const std::string &wanted) {
  for (auto &l : links)
    if (l->name == wanted) return l.get();
  for (auto &m : models)
    if (wanted.rfind(m->name + "::", 0) == 0)
      if (auto *l = m->FindLink(wanted.substr(m->name.size() + 2))) return l;
  return nullptr;
}

// ----- World -----
World::World(const std::string &n) : name(n) {
  Start();
  filters = std::make_unique<Filters>(*this);
  memory = std::make_unique<JPH::TempAllocatorImplWithMallocFallback>(32 * 1024 * 1024);
  jobs = std::make_unique<JPH::JobSystemSingleThreaded>(JPH::cMaxPhysicsJobs);
  system = std::make_unique<JPH::PhysicsSystem>();
  system->Init(16384, 0, 65536, 32768, *filters, *filters, *filters);
  auto settings = system->GetPhysicsSettings();
  settings.mAllowSleeping = false;  // Gazebo moves things without waking them
  settings.mNumVelocitySteps = 30;
  settings.mNumPositionSteps = 5;
  settings.mPenetrationSlop = 0.0002f;
  settings.mSpeculativeContactDistance = 0.01f;
  settings.mMinVelocityForRestitution = 0.1f;
  system->SetPhysicsSettings(settings);
  system->SetSimShapeFilter(filters.get());
  system->SetCombineFriction([](const JPH::Body &a, const JPH::SubShapeID &i, const JPH::Body &b, const JPH::SubShapeID &j) {
    return std::min(ShapeOf(a, i).mu, ShapeOf(b, j).mu);
  });
  system->SetCombineRestitution([](const JPH::Body &a, const JPH::SubShapeID &i, const JPH::Body &b, const JPH::SubShapeID &j) {
    return ShapeOf(a, i).restitution * ShapeOf(b, j).restitution;
  });
}

World::~World() {
  for (auto &j : attached) j->Remove();
  for (auto &top : models) {
    top->EachModel([](Model &m) { for (auto &j : m.joints) j->Remove(); });
    for (auto &r : top->rigids) RemoveBody(*r);
  }
}

void World::SetGravity(const V3 &g) {
  gravity = g;
  system->SetGravity(vec(g));
}

void World::AddBody(Rigid &r, const Iso &pose, double mass, const Eigen::Matrix3d &inertia, float gravityFactor, Model &top) {
  r.world = this;
  JPH::BodyCreationSettings s(new JPH::EmptyShape(vec(r.com)), rvec(pose.translation()), quat(Eigen::Quaterniond(pose.linear())),
                              r.fixed ? JPH::EMotionType::Static : JPH::EMotionType::Dynamic, r.fixed ? FIXED : MOVING);
  s.mAllowSleeping = false;
  s.mLinearDamping = s.mAngularDamping = 0;
  s.mMaxLinearVelocity = 1e5f;
  s.mMaxAngularVelocity = 1e5f;
  s.mApplyGyroscopicForce = true;
  s.mEnhancedInternalEdgeRemoval = true;
  s.mGravityFactor = gravityFactor;
  s.mOverrideMassProperties = JPH::EOverrideMassProperties::MassAndInertiaProvided;
  s.mMassPropertiesOverride.mMass = float(mass);
  JPH::Mat44 m = JPH::Mat44::sIdentity();
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) m(i, j) = float(inertia(i, j));
  s.mMassPropertiesOverride.mInertia = m;
  auto &groups = *filters->groups;
  groups.bodies[groups.next] = &r;
  s.mCollisionGroup = JPH::CollisionGroup(filters->groups, Group::Of(top), groups.next++);
  auto &bodies = system->GetBodyInterfaceNoLock();
  r.body = bodies.CreateBody(s);
  if (!r.body) {
    gzerr << "jolt: no room for more bodies" << std::endl;
    std::abort();
  }
  bodies.AddBody(r.body->GetID(), JPH::EActivation::Activate);
  movable += !r.fixed;
  changed = true;
}

void World::RemoveBody(Rigid &r) {
  if (!r.body) return;
  filters->groups->bodies.erase(r.body->GetCollisionGroup().GetSubGroupID());
  auto &bodies = system->GetBodyInterfaceNoLock();
  const auto body = r.body->GetID();
  bodies.RemoveBody(body);
  bodies.DestroyBody(body);
  r.body = nullptr;
  movable -= !r.fixed;
}

void World::Flush() {
  bool any = false;
  for (auto &top : models)
    for (auto &r : top->rigids) {
      if (!r->changed) continue;
      r->changed = false;
      any = true;
      JPH::StaticCompoundShapeSettings all;
      all.SetEmbedded();
      int shapes = 0;
      for (auto *link : r->links)
        for (auto &shape : link->shapes) {
          ++shapes;
          for (auto &leaf : shape->leaves) {
            const Iso at = link->inRigid * shape->pose * leaf.at;
            all.AddShape(vec(V3(at.translation())), quat(Eigen::Quaterniond(at.linear())), leaf.shape);
          }
        }
      JPH::RefConst<JPH::Shape> shape = new JPH::EmptyShape(vec(r->com));
      if (!all.mSubShapes.empty()) {
        const auto made = all.Create();
        if (made.HasError()) gzerr << "jolt: " << made.GetError() << std::endl;
        else shape = new JPH::OffsetCenterOfMassShape(made.Get(), vec(r->com) - made.Get()->GetCenterOfMass());
      }
      // Contacts that look the same way become one, unless Gazebo would no longer know whose they are.
      r->body->SetUseManifoldReduction(shapes < 2);
      system->GetBodyInterfaceNoLock().SetShape(r->body->GetID(), shape, false, JPH::EActivation::DontActivate);
    }
  if (any && changed) system->OptimizeBroadPhase();
  if (any) changed = false;
}

void World::Step(double dt) {
  Flush();
  if (dt <= 0) return;
  this->dt = dt;
  // Many things in contact are worth the threads; a few are done before these have woken up.
  const int wanted = movable < 100 ? 0 : std::min(4, int(std::thread::hardware_concurrency()) / 2);
  if (wanted != threads) {
    threads = wanted;
    if (threads) jobs = std::make_unique<JPH::JobSystemThreadPool>(JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers, threads - 1);
    else jobs = std::make_unique<JPH::JobSystemSingleThreaded>(JPH::cMaxPhysicsJobs);
  }
  const auto joints = [&](auto &&f) {
    for (auto &top : models) top->EachModel([&](Model &m) { for (auto &j : m.joints) f(*j); });
  };
  joints([&](Joint &j) { j.Before(dt); });
  for (auto &j : attached) j->Before(dt);
  for (auto &top : models)
    for (auto &r : top->rigids)
      if (!r->fixed) r->v0 = vec(r->body->GetLinearVelocity()), r->w0 = r->AngularVelocity();
  if (system->Update(float(dt), 1, memory.get(), jobs.get()) != JPH::EPhysicsUpdateError::None && !warned) {
    warned = true;
    gzerr << "jolt: too many contacts, some are left out" << std::endl;
  }
  for (auto &top : models)
    for (auto &r : top->rigids)
      if (!r->fixed) r->acc = (vec(r->body->GetLinearVelocity()) - r->v0) / dt, r->angularAcc = (r->AngularVelocity() - r->w0) / dt;
  joints([&](Joint &j) { j.After(dt); });
}

std::vector<Rigid *> World::Together(Model &model) {
  std::vector<Rigid *> all;
  std::set<Rigid *> seen;
  model.EachModel([&](Model &m) {
    for (auto &l : m.links)
      if (seen.insert(l->rigid).second) all.push_back(l->rigid);
  });
  for (std::size_t i = 0; i < all.size(); ++i)
    for (auto *j : all[i]->joints)
      for (auto *r : {j->parent, j->child})
        if (r && !r->fixed && seen.insert(r).second) all.push_back(r);
  return all;
}
}  // namespace robosim::jolt

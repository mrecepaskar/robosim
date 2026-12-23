// Runs gz-sim in-process. gz-transport topics and services stay available to
// other programs, which is what lets an unmodified PX4 connect.
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <stdexcept>
#include <unordered_set>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Material.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Physics.hh>
#include <gz/sim/components/Visual.hh>
#include <gz/sim/components/World.hh>
#include <sdf/sdf.hh>

#include "backend.hpp"

namespace robosim {
namespace {

using namespace gz::sim;

template <size_t N>
void SetText(char (&to)[N], const std::string &from) {
  std::snprintf(to, N, "%s", from.c_str());
}

rs_pose ToPose(const gz::math::Pose3d &p) {
  return {{p.Pos().X(), p.Pos().Y(), p.Pos().Z()},
          {p.Rot().W(), p.Rot().X(), p.Rot().Y(), p.Rot().Z()}};
}

rs_visual ToVisual(Entity id, const sdf::Geometry &g, const sdf::Material *material) {
  rs_visual v{};
  v.id = id;
  switch (g.Type()) {
    case sdf::GeometryType::BOX: {
      const auto s = g.BoxShape()->Size();
      v.shape = RS_SHAPE_BOX;
      v.size[0] = s.X(), v.size[1] = s.Y(), v.size[2] = s.Z();
      break;
    }
    case sdf::GeometryType::SPHERE:
      v.shape = RS_SHAPE_SPHERE;
      v.size[0] = g.SphereShape()->Radius();
      break;
    case sdf::GeometryType::CYLINDER:
      v.shape = RS_SHAPE_CYLINDER;
      v.size[0] = g.CylinderShape()->Radius();
      v.size[1] = g.CylinderShape()->Length();
      break;
    case sdf::GeometryType::PLANE:
      v.shape = RS_SHAPE_PLANE;
      v.size[0] = g.PlaneShape()->Size().X();
      v.size[1] = g.PlaneShape()->Size().Y();
      break;
    case sdf::GeometryType::MESH: {
      const auto *m = g.MeshShape();
      v.shape = RS_SHAPE_MESH;
      v.size[0] = m->Scale().X(), v.size[1] = m->Scale().Y(), v.size[2] = m->Scale().Z();
      SetText(v.mesh, asFullPath(m->Uri(), m->FilePath()));
      SetText(v.submesh, m->Submesh());
      break;
    }
    default:
      v.shape = RS_SHAPE_UNSUPPORTED;
  }
  const gz::math::Color c = material ? material->Diffuse() : gz::math::Color(0.7f, 0.7f, 0.7f, 1);
  v.diffuse[0] = c.R(), v.diffuse[1] = c.G(), v.diffuse[2] = c.B(), v.diffuse[3] = c.A();
  return v;
}

// Copies the scene out of the ECM after each step.
class SnapshotSystem : public System, public ISystemPostUpdate {
 public:
  void PostUpdate(const UpdateInfo &info, const EntityComponentManager &ecm) override {
    if (ecm.HasNewEntities() || ecm.HasEntitiesMarkedForRemoval() || entities_.empty())
      ReadScene(ecm);

    auto next = std::make_shared<Snapshot>();
    next->sim_time_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    next->scene_version = version_;
    if (const auto *physics = ecm.Component<components::Physics>(worldEntity(ecm)))
      next->requested_rtf = physics->Data().RealTimeFactor();
    next->entities = entities_;
    next->visuals = visuals_;
    next->poses.reserve(entities_.size());
    for (const auto &e : entities_)
      next->poses.push_back({e.id, ToPose(worldPose(e.id, ecm))});

    std::lock_guard lock(mutex_);
    latest_ = std::move(next);
  }

  std::shared_ptr<const Snapshot> Latest() const {
    std::lock_guard lock(mutex_);
    return latest_;
  }

 private:
  void ReadScene(const EntityComponentManager &ecm) {
    entities_.clear();
    visuals_.clear();
    // Entities being removed are still visible to Each during this step.
    std::unordered_set<Entity> removed;
    ecm.EachRemoved<components::ParentEntity>([&](const Entity &id, const auto *) {
      removed.insert(id);
      return true;
    });
    const auto add = [&](Entity id, const std::string &name, Entity parent, rs_kind kind) {
      if (removed.count(id)) return false;
      rs_entity e{};
      e.id = id;
      e.parent = ecm.Component<components::World>(parent) ? 0 : parent;
      e.kind = kind;
      SetText(e.name, name);
      entities_.push_back(e);
      return true;
    };
    ecm.Each<components::Model, components::Name, components::ParentEntity>(
        [&](const Entity &id, const auto *, const auto *n, const auto *p) {
          add(id, n->Data(), p->Data(), RS_MODEL);
          return true;
        });
    ecm.Each<components::Link, components::Name, components::ParentEntity>(
        [&](const Entity &id, const auto *, const auto *n, const auto *p) {
          add(id, n->Data(), p->Data(), RS_LINK);
          return true;
        });
    ecm.Each<components::Visual, components::Name, components::ParentEntity,
             components::Geometry>(
        [&](const Entity &id, const auto *, const auto *n, const auto *p, const auto *g) {
          if (add(id, n->Data(), p->Data(), RS_VISUAL)) {
            const auto *m = ecm.Component<components::Material>(id);
            visuals_.push_back(ToVisual(id, g->Data(), m ? &m->Data() : nullptr));
          }
          return true;
        });
    ++version_;
  }

  std::vector<rs_entity> entities_;
  std::vector<rs_visual> visuals_;
  uint64_t version_ = 0;
  mutable std::mutex mutex_;
  std::shared_ptr<const Snapshot> latest_ = std::make_shared<Snapshot>();
};

class GzBackend : public Backend {
 public:
  GzBackend(const std::string &world_file, const std::string &server_config) {
    ServerConfig config;
    if (!config.SetSdfFile(world_file))
      throw std::runtime_error("cannot use world file: " + world_file);
    if (!server_config.empty()) {
      const auto plugins = parsePluginsFromFile(server_config);
      if (plugins.empty())
        throw std::runtime_error("no plugins found in server config: " + server_config);
      for (const auto &p : plugins) config.AddPlugin(p);
    }
    server_ = std::make_unique<Server>(config);
    snapshot_ = std::make_shared<SnapshotSystem>();
    if (!server_->AddSystem(snapshot_).value_or(false))
      throw std::runtime_error("gz-sim did not load the world: " + world_file);

    Step(0);
    name_ = ReadWorld(world_file);
  }

  void Step(uint32_t steps) override {
    // steps = 0 is one update with the clock stopped; the pause state survives it.
    const bool was_paused = paused_;
    if (steps == 0) {
      RunOne(true);
      if (paused_) paused_ = was_paused;
      return;
    }
    // One iteration per Run call: a pause request arriving over gz-transport in
    // the middle of a longer Run would block it until somebody unpauses.
    for (uint32_t i = 0; i < steps; ++i) {
      RunOne(paused_);
      if (paused_) return;
    }
  }

  void SetPaused(bool paused) override { paused_ = paused; }
  bool Paused() const override { return paused_; }

  std::shared_ptr<const Snapshot> Latest() const override { return snapshot_->Latest(); }
  const std::string &WorldName() const override { return name_; }
  int64_t StepSizeNs() const override { return step_ns_; }

 private:
  void RunOne(bool paused) {
    // gz-sim would otherwise sleep to hold the world's real_time_factor, and
    // it restores that whenever physics parameters change.
    server_->SetUpdatePeriod(std::chrono::nanoseconds(0));
    if (!(paused ? server_->RunOnce(true) : server_->Run(true, 1, false)))
      throw std::runtime_error("gz-sim refused to run");
    // /world/<name>/control may have changed the state during the update.
    paused_ = server_->Paused().value_or(paused);
  }

  std::string ReadWorld(const std::string &file) {
    sdf::Root root;
    root.Load(file);
    const auto *world = root.WorldByIndex(0);
    if (!world) throw std::runtime_error("no <world> in " + file);
    if (const auto *physics = world->PhysicsDefault())
      step_ns_ = std::llround(physics->MaxStepSize() * 1e9);
    return world->Name();
  }

  std::unique_ptr<Server> server_;
  std::shared_ptr<SnapshotSystem> snapshot_;
  std::string name_;
  int64_t step_ns_ = 1'000'000;
  std::atomic<bool> paused_{false};
};

}  // namespace

std::unique_ptr<Backend> MakeGzBackend(const std::string &world_file,
                                       const std::string &server_config) {
  return std::make_unique<GzBackend>(world_file, server_config);
}

}  // namespace robosim

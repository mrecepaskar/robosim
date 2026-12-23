// Runs gz-sim in-process. gz-transport topics and services stay available to
// other programs, which is what lets an unmodified PX4 connect.
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

#include <gz/common/Util.hh>
#include <gz/msgs/camera_info.pb.h>
#include <gz/msgs/convert/Pose.hh>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/sdf_generator_config.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/SdfEntityCreator.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Camera.hh>
#include <gz/sim/components/DepthCamera.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/GpuLidar.hh>
#include <gz/sim/components/Lidar.hh>
#include <gz/sim/components/Light.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Material.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Physics.hh>
#include <gz/sim/components/RgbdCamera.hh>
#include <gz/sim/components/Scene.hh>
#include <gz/sim/components/Sensor.hh>
#include <gz/sim/components/SphericalCoordinates.hh>
#include <gz/sim/components/Visual.hh>
#include <gz/sim/components/World.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>
#include <gz/transport/TopicUtils.hh>
#include <sdf/Heightmap.hh>
#include <sdf/Camera.hh>
#include <sdf/Pbr.hh>
#include <sdf/Sensor.hh>
#include <sdf/sdf.hh>

#include "backend.hpp"
#include "lidar.hpp"
#include "messages.hpp"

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
      SetText(v.mesh, gz::common::findFile(asFullPath(m->Uri(), m->FilePath())));
      SetText(v.submesh, m->Submesh());
      v.center_submesh = m->CenterSubmesh();
      break;
    }
    case sdf::GeometryType::HEIGHTMAP: {
      const auto *h = g.HeightmapShape();
      v.shape = RS_SHAPE_HEIGHTMAP;
      SetText(v.mesh, gz::common::findFile(asFullPath(h->Uri(), h->FilePath())));
      v.sampling = static_cast<int32_t>(h->Sampling());
      for (int k = 0; k < 3; ++k) v.size[k] = h->Size()[k], v.offset[k] = h->Position()[k];
      break;
    }
    default:
      v.shape = RS_SHAPE_UNSUPPORTED;
  }
  const gz::math::Color c = material ? material->Diffuse() : gz::math::Color(0.7f, 0.7f, 0.7f, 1);
  v.diffuse[0] = c.R(), v.diffuse[1] = c.G(), v.diffuse[2] = c.B(), v.diffuse[3] = c.A();
  v.has_material = material != nullptr;
  v.roughness = 0.5f;
  const sdf::Pbr *pbr = material ? material->PbrMaterial() : nullptr;
  if (const auto *metal = pbr ? pbr->Workflow(sdf::PbrWorkflowType::METAL) : nullptr) {
    v.metallic = static_cast<float>(metal->Metalness());
    v.roughness = static_cast<float>(metal->Roughness());
    const auto map = [&](auto &to, const std::string &uri) {
      if (!uri.empty()) SetText(to, gz::common::findFile(asFullPath(uri, material->FilePath())));
    };
    map(v.albedo_map, metal->AlbedoMap());
    map(v.normal_map, metal->NormalMap());
    map(v.roughness_map, metal->RoughnessMap());
    map(v.metalness_map, metal->MetalnessMap());
  }
  return v;
}

Ground ToGround(const sdf::Heightmap &h) {
  Ground ground;
  auto &layers = ground.layers;
  uint64_t blend = 0;
  for (uint64_t i = 0; i < h.TextureCount(); ++i) {
    const auto *t = h.TextureByIndex(i);
    rs_ground_layer l{};
    l.size = t->Size();
    const auto find = [&](auto &to, const std::string &uri) {
      if (!uri.empty()) SetText(to, gz::common::findFile(asFullPath(uri, h.FilePath())));
    };
    find(l.diffuse, t->Diffuse());
    find(l.normal, t->Normal());
    // Our addition to SDF: rock that shows on steep ground at any height. It takes no <blend>.
    if (const auto e = t->Element(); e && e->HasElement("robosim:slope")) l.slope = e->Get<double>("robosim:slope");
    if (i && l.slope == 0) {
      if (const auto *b = h.BlendByIndex(blend++)) l.min_height = b->MinHeight(), l.fade = b->FadeDistance();
    }
    layers.push_back(l);
  }
  // Also ours: an aerial photo gives the colours, the images above the detail.
  if (const auto e = h.Element(); e && e->HasElement("robosim:photo"))
    ground.photo = gz::common::findFile(asFullPath(e->Get<std::string>("robosim:photo"), h.FilePath()));
  return ground;
}

rs_light ToLight(Entity id, const sdf::Light &from) {
  rs_light l{};
  l.id = id;
  switch (from.Type()) {
    case sdf::LightType::POINT: l.type = RS_LIGHT_POINT; break;
    case sdf::LightType::SPOT: l.type = RS_LIGHT_SPOT; break;
    case sdf::LightType::DIRECTIONAL: l.type = RS_LIGHT_DIRECTIONAL; break;
    default: break;
  }
  l.on = from.LightOn();
  l.cast_shadows = from.CastShadows();
  const auto c = from.Diffuse();
  l.diffuse[0] = c.R(), l.diffuse[1] = c.G(), l.diffuse[2] = c.B();
  l.intensity = static_cast<float>(from.Intensity());
  l.range = from.AttenuationRange();
  const auto d = from.Direction().Normalized();
  l.direction[0] = d.X(), l.direction[1] = d.Y(), l.direction[2] = d.Z();
  l.inner_angle = from.SpotInnerAngle().Radian();
  l.outer_angle = from.SpotOuterAngle().Radian();
  return l;
}

// The topics of one camera. Names follow gz-sim, so existing bridges keep working.
struct CameraTopics {
  using Publisher = gz::transport::Node::Publisher;
  rs_camera camera{};
  std::string frame;
  mutable Publisher color, depth, info;
  std::atomic<uint32_t> sequence{0};

  CameraTopics(gz::transport::Node &node, const rs_camera &c, const sdf::Sensor &sensor,
               const std::string &scope, const std::string &tf_name)
      : camera(c) {
    const sdf::Camera &lens = *sensor.CameraSensor();
    const bool both = c.color && c.depth;
    const char *own = c.color ? "/image" : "/depth_image";
    std::string base = sensor.Topic();
    std::string first = both ? (base.empty() ? scope : base) + "/image"
                             : (base.empty() ? scope + own : base);
    first = gz::transport::TopicUtils::AsValidTopic(first);
    if (first.empty()) throw std::runtime_error("not a valid camera topic: " + base);
    if (first[0] != '/') first = '/' + first;
    SetText(camera.topic, first);
    const std::string folder = first.substr(0, first.rfind('/') + 1);
    std::string about = gz::transport::TopicUtils::AsValidTopic(lens.CameraInfoTopic());
    if (about.empty()) about = folder + "camera_info";
    if (c.color) color = node.Advertise<gz::msgs::Image>(first);
    if (c.depth) depth = node.Advertise<gz::msgs::Image>(both ? folder + "depth_image" : first);
    info = node.Advertise<gz::msgs::CameraInfo>(about);

    frame = lens.OpticalFrameId();
    if (frame.empty()) frame = SensorFrame(sensor, tf_name);
  }

  bool Wanted() const {
    return (camera.color && color.HasConnections()) || (camera.depth && depth.HasConnections()) ||
           info.HasConnections();
  }

  void Publish(rs_image_format format, int64_t time, const void *pixels, size_t size) {
    const bool is_color = format == RS_IMAGE_RGB8;
    if (!is_color && format != RS_IMAGE_DEPTH32F) throw std::runtime_error("unknown image format");
    if (!(is_color ? camera.color : camera.depth))
      throw std::runtime_error("the camera does not make this kind of image");
    const uint32_t step = camera.width * (is_color ? 3 : 4);
    if (size != size_t{step} * camera.height) throw std::runtime_error("the image has the wrong size");

    gz::msgs::Image image;
    SetTime(image.mutable_header(), time);
    SetField(image.mutable_header(), "frame_id", frame);
    SetField(image.mutable_header(), "seq", std::to_string(sequence++));
    image.set_width(camera.width);
    image.set_height(camera.height);
    image.set_step(step);
    image.set_pixel_format_type(is_color ? gz::msgs::PixelFormatType::RGB_INT8
                                         : gz::msgs::PixelFormatType::R_FLOAT32);
    image.set_data(pixels, size);
    (is_color ? color : depth).Publish(image);
    if (is_color || !camera.color) info.Publish(Info(time));
  }

 private:
  gz::msgs::CameraInfo Info(int64_t time) const {
    gz::msgs::CameraInfo m;
    SetTime(m.mutable_header(), time);
    SetField(m.mutable_header(), "frame_id", frame);
    m.set_width(camera.width);
    m.set_height(camera.height);
    const double f = camera.width / (2 * std::tan(camera.horizontal_fov / 2));
    const double cx = camera.width / 2.0, cy = camera.height / 2.0;
    m.mutable_distortion()->set_model(gz::msgs::CameraInfo::Distortion::PLUMB_BOB);
    for (int i = 0; i < 5; ++i) m.mutable_distortion()->add_k(0);
    for (double v : {f, 0.0, cx, 0.0, f, cy, 0.0, 0.0, 1.0}) m.mutable_intrinsics()->add_k(v);
    for (double v : {f, 0.0, cx, 0.0, 0.0, f, cy, 0.0, 0.0, 0.0, 1.0, 0.0})
      m.mutable_projection()->add_p(v);
    for (int i = 0; i < 9; ++i) m.add_rectification_matrix(i % 4 == 0);
    return m;
  }
};

rs_environment ReadEnvironment(const EntityComponentManager &ecm) {
  rs_environment e{};
  const Entity world = worldEntity(ecm);
  if (const auto *scene = ecm.Component<components::Scene>(world)) {
    const auto a = scene->Data().Ambient(), b = scene->Data().Background();
    e.ambient[0] = a.R(), e.ambient[1] = a.G(), e.ambient[2] = a.B();
    e.background[0] = b.R(), e.background[1] = b.G(), e.background[2] = b.B();
    if (const auto *sky = scene->Data().Sky()) {
      e.sky = 1;
      e.time_of_day = sky->Time();
    }
  }
  if (const auto *origin = ecm.Component<components::SphericalCoordinates>(world)) {
    const auto &o = origin->Data();
    e.has_origin = 1;
    e.latitude = o.LatitudeReference().Degree();
    e.longitude = o.LongitudeReference().Degree();
    e.elevation = o.ElevationReference();
    e.heading = o.HeadingOffset().Degree();
  }
  return e;
}

gz::math::Pose3d FromPose(const rs_pose &p) {
  gz::math::Quaterniond q(p.q[0], p.q[1], p.q[2], p.q[3]);
  if (!std::isfinite(p.p[0] + p.p[1] + p.p[2]) || !q.IsFinite() || q == gz::math::Quaterniond::Zero)
    throw std::runtime_error("the pose is not valid");
  q.Normalize();
  return {{p.p[0], p.p[1], p.p[2]}, q};
}

// Runs inside gz-sim: applies the queued edit before each update and copies the
// scene out of the ECM after it.
class SceneSystem : public System,
                    public ISystemConfigure,
                    public ISystemPreUpdate,
                    public ISystemPostUpdate {
 public:
  using Edit = std::function<void(EntityComponentManager &, SdfEntityCreator &)>;

  // Set by the stepping thread between updates, so it needs no lock.
  Edit edit;
  std::exception_ptr edit_error;

  void Configure(const Entity &world, const std::shared_ptr<const sdf::Element> &,
                 EntityComponentManager &ecm, EventManager &events) override {
    events_ = &events;
    if (const auto *name = ecm.Component<components::Name>(world))
      tf_ = node_.Advertise<gz::msgs::Pose_V>("/world/" + name->Data() + "/tf");
  }

  void PreUpdate(const UpdateInfo &, EntityComponentManager &ecm) override {
    if (!edit) return;
    try {
      SdfEntityCreator creator(ecm, *events_);
      edit(ecm, creator);
    } catch (...) {
      edit_error = std::current_exception();
    }
    edit = nullptr;
  }

  void PostUpdate(const UpdateInfo &info, const EntityComponentManager &ecm) override {
    if (ecm.HasNewEntities() || ecm.HasEntitiesMarkedForRemoval() || entities_.empty())
      ReadScene(ecm);
    PublishTf(info, ecm);

    auto next = std::make_shared<Snapshot>();
    next->sim_time_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    next->scene_version = version_;
    if (const auto *physics = ecm.Component<components::Physics>(worldEntity(ecm)))
      next->requested_rtf = physics->Data().RealTimeFactor();
    next->scene = scene_;
    next->environment = ReadEnvironment(ecm);
    next->poses.reserve(entities_.size());
    for (const auto &e : entities_)
      next->poses.push_back({e.id, ToPose(worldPose(e.id, ecm))});
    if (!info.paused) lidars_.Update(next->sim_time_ns, next->poses);

    std::lock_guard lock(mutex_);
    latest_ = std::move(next);
  }

  std::shared_ptr<const Snapshot> Latest() const {
    std::lock_guard lock(mutex_);
    return latest_;
  }

  // Null when there is no such camera (any more).
  std::shared_ptr<CameraTopics> Topics(rs_id camera) const {
    std::lock_guard lock(mutex_);
    const auto it = topics_.find(camera);
    return it == topics_.end() ? nullptr : it->second;
  }

 private:
  struct Frame {
    Entity id;
    std::string name, parent;
  };

  // A transform tree with frame names, ready for ROS 2: world -> x500_0 ->
  // x500_0/base_link. gz-sim's own pose/info has its names where ros_gz_bridge
  // does not look, so they arrive empty in ROS.
  void PublishTf(const UpdateInfo &info, const EntityComponentManager &ecm) {
    constexpr auto kPeriod = std::chrono::milliseconds(20);
    const bool rewound = info.simTime < last_tf_;
    if (info.paused || !tf_.HasConnections() || (!rewound && info.simTime - last_tf_ < kPeriod))
      return;
    last_tf_ = info.simTime;
    gz::msgs::Pose_V msg;
    const auto time = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    SetTime(msg.mutable_header(), time);
    for (const auto &f : frames_) {
      const auto *pose = ecm.Component<components::Pose>(f.id);
      if (!pose) continue;
      auto *out = msg.add_pose();
      gz::msgs::Set(out, pose->Data());
      out->set_name(f.name);
      out->set_id(static_cast<uint32_t>(f.id));
      SetTime(out->mutable_header(), time);
      SetField(out->mutable_header(), "frame_id", f.parent);
      SetField(out->mutable_header(), "child_frame_id", f.name);
    }
    tf_.Publish(msg);
  }

  void ReadFrames() {
    std::unordered_map<uint64_t, const rs_entity *> by_id;
    for (const auto &e : entities_) by_id[e.id] = &e;
    const std::function<std::string(uint64_t)> path = [&](uint64_t id) -> std::string {
      const auto it = by_id.find(id);
      if (it == by_id.end()) return "world";
      const std::string name = it->second->name;
      return it->second->parent ? path(it->second->parent) + "/" + name : name;
    };
    frames_.clear();
    for (const auto &e : entities_)
      if (e.kind == RS_MODEL || e.kind == RS_LINK || e.kind == RS_SENSOR)
        frames_.push_back({e.id, path(e.id), path(e.parent)});
  }

  void ReadLidars(const EntityComponentManager &ecm) {
    std::vector<LidarSpec> found;
    for (const auto &f : frames_) {
      const sdf::Sensor *sensor = nullptr;
      if (const auto *gpu = ecm.Component<components::GpuLidar>(f.id)) sensor = &gpu->Data();
      else if (const auto *cpu = ecm.Component<components::Lidar>(f.id)) sensor = &cpu->Data();
      if (sensor && sensor->LidarSensor())
        found.push_back({f.id, *sensor, scopedName(f.id, ecm, "/"), f.name});
    }
    lidars_.SetScene(found, {scene_, &scene_->visuals});
  }

  // Cameras keep their publishers while they exist.
  void ReadCameras(const EntityComponentManager &ecm) {
    cameras_.clear();
    std::unordered_map<rs_id, std::shared_ptr<CameraTopics>> topics;
    for (const auto &f : frames_) {
      const sdf::Sensor *sensor = nullptr;
      rs_camera c{};
      if (const auto *found = ecm.Component<components::Camera>(f.id))
        sensor = &found->Data(), c.color = 1;
      else if (const auto *found = ecm.Component<components::DepthCamera>(f.id))
        sensor = &found->Data(), c.depth = 1;
      else if (const auto *found = ecm.Component<components::RgbdCamera>(f.id))
        sensor = &found->Data(), c.color = c.depth = 1;
      const sdf::Camera *lens = sensor ? sensor->CameraSensor() : nullptr;
      if (!lens) continue;
      auto &entry = topics[f.id];
      if (const auto old = topics_.find(f.id); old != topics_.end()) {
        entry = old->second;
      } else {
        c.id = f.id;
        c.width = lens->ImageWidth();
        c.height = lens->ImageHeight();
        c.horizontal_fov = lens->HorizontalFov().Radian();
        c.near_clip = lens->NearClip();
        c.far_clip = lens->FarClip();
        c.depth_near = lens->HasDepthNearClip() ? lens->DepthNearClip() : c.near_clip;
        c.depth_far = lens->HasDepthFarClip() ? lens->DepthFarClip() : c.far_clip;
        c.update_rate = sensor->UpdateRate();
        entry = std::make_shared<CameraTopics>(node_, c, *sensor, scopedName(f.id, ecm, "/"), f.name);
      }
      cameras_.push_back(entry->camera);
    }
    std::lock_guard lock(mutex_);
    topics_ = std::move(topics);
  }

  void ReadScene(const EntityComponentManager &ecm) {
    entities_.clear();
    visuals_.clear();
    lights_.clear();
    grounds_.clear();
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
            if (const auto *h = g->Data().HeightmapShape()) grounds_[id] = ToGround(*h);
          }
          return true;
        });
    ecm.Each<components::Light, components::Name, components::ParentEntity>(
        [&](const Entity &id, const auto *l, const auto *n, const auto *p) {
          if (add(id, n->Data(), p->Data(), RS_LIGHT)) lights_.push_back(ToLight(id, l->Data()));
          return true;
        });
    ecm.Each<components::Sensor, components::Name, components::ParentEntity>(
        [&](const Entity &id, const auto *, const auto *n, const auto *p) {
          add(id, n->Data(), p->Data(), RS_SENSOR);
          return true;
        });
    ReadFrames();
    ReadCameras(ecm);
    scene_ = std::make_shared<Scene>(Scene{entities_, visuals_, lights_, cameras_, grounds_});
    ReadLidars(ecm);
    ++version_;
  }

  EventManager *events_ = nullptr;
  std::vector<rs_entity> entities_;
  std::vector<rs_visual> visuals_;
  std::vector<rs_light> lights_;
  std::map<rs_id, Ground> grounds_;
  std::vector<rs_camera> cameras_;
  std::vector<Frame> frames_;
  std::unordered_map<rs_id, std::shared_ptr<CameraTopics>> topics_;  // guarded by mutex_
  gz::transport::Node node_;
  gz::transport::Node::Publisher tf_;
  LidarSystem lidars_{node_};
  std::shared_ptr<const Scene> scene_ = std::make_shared<Scene>();
  std::chrono::steady_clock::duration last_tf_{0};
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
    scene_ = std::make_shared<SceneSystem>();
    if (!server_->AddSystem(scene_).value_or(false))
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

  bool CameraWanted(rs_id camera) const override {
    const auto topics = scene_->Topics(camera);
    return topics && topics->Wanted();
  }

  void PublishImage(rs_id camera, rs_image_format format, int64_t time, const void *pixels,
                    size_t size) override {
    const auto topics = scene_->Topics(camera);
    if (!topics) throw std::runtime_error("no camera " + std::to_string(camera));
    topics->Publish(format, time, pixels, size);
  }

  std::shared_ptr<const Snapshot> Latest() const override { return scene_->Latest(); }
  const std::string &WorldName() const override { return name_; }
  int64_t StepSizeNs() const override { return step_ns_; }

  rs_id Spawn(const std::string &source, const std::string &name,
              const rs_pose &pose) override {
    const auto at = FromPose(pose);
    const size_t start = source.find_first_not_of(" \t\r\n");
    if (start == std::string::npos) throw std::runtime_error("the model source is empty");
    std::string text = source;
    if (source[start] != '<') {
      const std::string uri = source[start] == '/' ? "file://" + source : source;
      if (uri.find_first_of("<>&") != std::string::npos)
        throw std::runtime_error("not a valid model URI: " + source);
      text = "<sdf version='1.9'><include><uri>" + uri + "</uri></include></sdf>";
    }
    sdf::Root root;
    const sdf::Errors errors = root.LoadSdfString(text, sdf::ParserConfig::GlobalConfig());
    if (!errors.empty()) throw std::runtime_error(errors.front().Message());
    if (!root.Model()) throw std::runtime_error("the source contains no model");

    sdf::Model model = *root.Model();
    if (!name.empty()) model.SetName(name);
    rs_id id = 0;
    Apply([&](EntityComponentManager &ecm, SdfEntityCreator &creator) {
      const Entity world = worldEntity(ecm);
      const std::string base = model.Name();
      for (int i = 1; ecm.EntityByComponents(components::Name(model.Name()),
                                             components::ParentEntity(world)) != kNullEntity;
           ++i)
        model.SetName(base + "_" + std::to_string(i));
      id = creator.CreateEntities(&model);
      creator.SetParent(id, world);
      ecm.SetComponentData<components::Pose>(id, at);
    });
    return id;
  }

  void Remove(rs_id model) override {
    Apply([&](EntityComponentManager &ecm, SdfEntityCreator &creator) {
      RequireTopLevelModel(ecm, model);
      creator.RequestRemoveEntity(model);
    });
  }

  void SetPose(rs_id model, const rs_pose &pose) override {
    const auto to = FromPose(pose);
    Apply([&](EntityComponentManager &ecm, SdfEntityCreator &) {
      RequireTopLevelModel(ecm, model);
      Model(model).SetWorldPoseCmd(ecm, to);
    });
  }

  std::string ModelSdf(rs_id model) override {
    std::string text;
    Apply([&](EntityComponentManager &ecm, SdfEntityCreator &) {
      RequireTopLevelModel(ecm, model);
      const auto *source = ecm.Component<components::ModelSdf>(model);
      if (!source) throw std::runtime_error("the model has no SDF description");
      sdf::Model copy = source->Data();
      copy.SetName(ecm.ComponentData<components::Name>(model).value_or(copy.Name()));
      text = "<sdf version='" SDF_PROTOCOL_VERSION "'>" + copy.ToElement()->ToString("") + "</sdf>";
    });
    return text;
  }

  void Save(const std::string &path) override {
    gz::msgs::SdfGeneratorConfig request;
    request.mutable_global_entity_gen_config()->mutable_expand_include_tags()->set_data(true);
    gz::msgs::StringMsg reply;
    bool ok = false;
    // gz-sim reads the scene without a lock here, so no step may be running.
    if (!node_.Request("/world/" + name_ + "/generate_world_sdf", request, 5000, reply, ok) || !ok)
      throw std::runtime_error("gz-sim could not write out the world");
    // Written next to the target first: a failed save must not destroy a good file.
    const std::string part = path + ".part";
    std::ofstream file(part, std::ios::binary);
    file << reply.data();
    file.close();
    std::error_code error;
    if (file) std::filesystem::rename(part, path, error);
    if (!file || error) throw std::runtime_error("cannot write " + path);
  }

 private:
  static void RequireTopLevelModel(const EntityComponentManager &ecm, Entity id) {
    if (!ecm.Component<components::Model>(id) ||
        !ecm.Component<components::World>(ecm.ParentEntity(id)))
      throw std::runtime_error("entity " + std::to_string(id) + " is not a top-level model");
  }

  void Apply(SceneSystem::Edit edit) {
    scene_->edit = std::move(edit);
    scene_->edit_error = nullptr;
    Step(0);
    if (scene_->edit_error) std::rethrow_exception(scene_->edit_error);
  }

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

  gz::transport::Node node_;
  std::unique_ptr<Server> server_;
  std::shared_ptr<SceneSystem> scene_;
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

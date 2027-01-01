// Runs gz-sim in-process. gz-transport topics and services stay available to
// other programs, which is what lets an unmodified PX4 connect.
#include <dlfcn.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <deque>
#include <functional>
#include <map>
#include <regex>
#include <fstream>
#include <mutex>
#include <signal.h>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

#include <tinyxml2.h>

#include <gz/common/Mesh.hh>
#include <gz/common/MeshManager.hh>
#include <gz/common/Util.hh>
#include <gz/msgs/convert/Pose.hh>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/sdf_generator_config.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/InstallationDirectories.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/SdfEntityCreator.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/transport/log/Log.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Actor.hh>
#include <gz/sim/components/Atmosphere.hh>
#include <gz/sim/components/BoundingBoxCamera.hh>
#include <gz/sim/components/CastShadows.hh>
#include <gz/sim/components/Camera.hh>
#include <gz/sim/components/CustomSensor.hh>
#include <gz/sim/components/DepthCamera.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/GpuLidar.hh>
#include <gz/sim/components/LaserRetro.hh>
#include <gz/sim/components/Lidar.hh>
#include <gz/sim/components/Light.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Material.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/LinearVelocitySeed.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/ParticleEmitter.hh>
#include <gz/sim/components/Physics.hh>
#include <gz/sim/components/PhysicsCmd.hh>
#include <gz/sim/components/RgbdCamera.hh>
#include <gz/sim/components/Scene.hh>
#include <gz/sim/components/SegmentationCamera.hh>
#include <gz/sim/components/SemanticLabel.hh>
#include <gz/sim/components/Sensor.hh>
#include <gz/sim/components/SphericalCoordinates.hh>
#include <gz/sim/components/SourceFilePath.hh>
#include <gz/sim/components/Static.hh>
#include <gz/sim/components/Temperature.hh>
#include <gz/sim/components/TemperatureRange.hh>
#include <gz/sim/components/ThermalCamera.hh>
#include <gz/sim/components/Visual.hh>
#include <gz/sim/components/WideAngleCamera.hh>
#include <gz/sim/components/World.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>
#include <gz/transport/TopicUtils.hh>
#include <sdf/Heightmap.hh>
#include <sdf/Camera.hh>
#include <sdf/Pbr.hh>
#include <sdf/Sensor.hh>
#include <sdf/sdf.hh>

#include "actors.hpp"
#include "backend.hpp"
#include "camera.hpp"
#include "climate.hpp"
#include "clouds.hpp"
#include "bare_meshes.hpp"
#include "lean_sdf.hpp"
#include "battery.hpp"
#include "launcher.hpp"
#include "radios.hpp"
#include "map.hpp"
#include "model_check.hpp"
#include "motor_faults.hpp"
#include "faults.hpp"
#include "found_file.hpp"
#include "hearing.hpp"
#include "markers.hpp"
#include "mesh.hpp"
#include "ray_sensors.hpp"
#include "routes.hpp"
#include "strips.hpp"
#include "talk.hpp"
#include "warmth.hpp"
#include "stale_contacts.hpp"
#include "messages.hpp"
#include "physics.hpp"
#include "urdf.hpp"
#include "wind_clock.hpp"
#include "words.hpp"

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
      SetText(v.mesh, FoundFile(asFullPath(m->Uri(), m->FilePath())));
      SetText(v.submesh, m->Submesh());
      v.center_submesh = m->CenterSubmesh();
      break;
    }
    case sdf::GeometryType::HEIGHTMAP: {
      const auto *h = g.HeightmapShape();
      v.shape = RS_SHAPE_HEIGHTMAP;
      SetText(v.mesh, FoundFile(asFullPath(h->Uri(), h->FilePath())));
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
      if (!uri.empty()) SetText(to, FoundFile(asFullPath(uri, material->FilePath())));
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
      if (!uri.empty()) SetText(to, FoundFile(asFullPath(uri, h.FilePath())));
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
    ground.photo = FoundFile(asFullPath(e->Get<std::string>("robosim:photo"), h.FilePath()));
  if (const auto e = h.Element(); e && e->HasElement("robosim:fields")) {
    std::istringstream place(e->HasElement("robosim:fields_place") ? e->Get<std::string>("robosim:fields_place") : "");
    if (place >> ground.field_place[0] >> ground.field_place[1] >> ground.field_place[2] && ground.field_place[2] > 0)
      ground.fields = FoundFile(asFullPath(e->Get<std::string>("robosim:fields"), h.FilePath()));
  }
  return ground;
}

/// The text of a world without the models of which nothing is asked here. Read by sdformat, a village of 500 models takes 4 GB.
std::string WithoutPlainModels(const std::string &world) {
  std::string out;
  size_t done = 0;
  for (size_t at; (at = world.find("<model ", done)) != std::string::npos;) {
    size_t end = at, depth = 0;  // models stand in models
    do {
      const size_t opens = world.find("<model ", end), closes = world.find("</model>", end);
      if (closes == std::string::npos) return out.append(world, done);
      opens < closes ? (++depth, end = opens + 7) : (--depth, end = closes + 8);
    } while (depth > 0);
    const std::string_view model(world.data() + at, end - at);
    const bool asked = model.find("<heightmap") != model.npos || model.find("<robosim:") != model.npos;
    out.append(world, done, (asked ? end : at) - done), done = end;
  }
  return out.append(world, done);
}

// The states of a recording hold no elements of our own, but its first message is the whole
// world as text. This gives the heightmaps in it and the length of its steps.
// `as_written` gets the world with all that is ours in it (sky, wind, temperature, sounds), which the states do not hold.
std::vector<sdf::Heightmap> RecordedGrounds(const std::string &recording, double &step, std::optional<sdf::World> &as_written) {
  std::vector<sdf::Heightmap> grounds;
  gz::transport::log::Log log;
  if (!log.Open(recording, std::ios_base::in)) throw std::runtime_error("cannot read the recording: " + recording);
  for (const auto &m : log.QueryMessages(gz::transport::log::TopicPattern(std::regex(".*/sdf")))) {
    gz::msgs::StringMsg text;
    sdf::Root root;
    if (!text.ParseFromString(m.Data())) continue;
    root.LoadSdfString("<sdf version='" SDF_PROTOCOL_VERSION "'>" + WithoutPlainModels(text.data()) + "</sdf>");  // errors, too, may leave a usable world
    const std::function<void(const sdf::Model &)> look = [&](const sdf::Model &model) {
      for (uint64_t i = 0; i < model.ModelCount(); ++i) look(*model.ModelByIndex(i));
      for (uint64_t i = 0; i < model.LinkCount(); ++i)
        for (uint64_t j = 0; j < model.LinkByIndex(i)->VisualCount(); ++j) {
          const auto *g = model.LinkByIndex(i)->VisualByIndex(j)->Geom();
          if (const auto *h = g ? g->HeightmapShape() : nullptr) grounds.push_back(*h);
        }
    };
    const auto *world = root.WorldByIndex(0);
    for (uint64_t i = 0; world && i < world->ModelCount(); ++i) look(*world->ModelByIndex(i));
    if (const auto *physics = world ? world->PhysicsDefault() : nullptr) step = physics->MaxStepSize();
    if (world && world->Element() && !as_written) {
      as_written = *world;
      // Nothing but the recording moves things.
      while (as_written->Element()->HasElement("robosim:route")) as_written->Element()->RemoveChild(as_written->Element()->FindElement("robosim:route"));
    }
  }
  return grounds;
}

Ground ToGround(const sdf::Heightmap &played, const std::vector<sdf::Heightmap> &recorded) {
  const std::string path = asFullPath(played.Uri(), played.FilePath());
  const auto ends = [&](const std::string &with) { return path.size() > with.size() && !path.compare(path.size() - with.size(), std::string::npos, with); };
  for (sdf::Heightmap h : recorded) {
    // model://NAME/FILE is the same wherever the models lie: here, in another folder, or on the computer that recorded.
    const auto scheme = h.Uri().find("://");
    const bool same = h.Uri() == played.Uri() || (scheme != std::string::npos && ends(h.Uri().substr(scheme + 2)));
    if (!same) {
      // The text has the path as it was written, relative to a folder that only the state knows.
      if (scheme != std::string::npos || !ends(h.Uri())) continue;
      h.SetFilePath(path.substr(0, path.size() - h.Uri().size()) + "world.sdf");
    }
    return ToGround(h);
  }
  return ToGround(played);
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

constexpr char kWeather[] = "robosim:weather";

rs_weather ReadWeather(const EntityComponentManager &ecm) {
  rs_weather w{};
  const auto *world = ecm.Component<components::WorldSdf>(worldEntity(ecm));
  const auto all = world ? world->Data().Element() : nullptr;
  if (!all || !all->HasElement(kWeather)) return w;
  const auto from = all->FindElement(kWeather);
  const auto read = [&](const char *name, double most, double otherwise) {
    double value = otherwise;
    const auto text = from->GetAttribute(name);
    if (text && (!text->Get(value) || !std::isfinite(value) || value < 0)) {
      std::fprintf(stderr, "[robosim] weather: %s is not valid: %s\n", name, text->GetAsString().c_str());
      value = otherwise;
    }
    return std::min(value, most);
  };
  // sky="storm" gives the values that are not written.
  if (const auto sky = from->GetAttribute("sky")) try {
      w = SkyNamed(sky->GetAsString()).weather;
    } catch (const std::exception &error) {
      std::fprintf(stderr, "[robosim] weather: %s\n", error.what());
    }
  w.visibility = read("visibility", 1e6, w.visibility);
  w.rain = read("rain", 200, w.rain);
  w.clouds = read("clouds", 1, w.clouds);
  w.wet = read("wet", 1, std::max(w.wet, w.rain > 0 ? 1.0 : 0.0));
  w.snow = read("snow", 50, w.snow);
  if (const auto season = from->GetAttribute("season")) try {
      w.season = SeasonNamed(season->GetAsString());
    } catch (const std::exception &error) {
      std::fprintf(stderr, "[robosim] weather: %s\n", error.what());
    }
  w.snow_cover = read("snow_cover", 1, std::max(w.snow_cover, w.snow > 0 && !from->GetAttribute("sky") ? 1.0 : 0.0));
  return w;
}

constexpr char kClouds[] = "robosim:clouds";
constexpr char kWind[] = "robosim:wind";
struct WindKey {
  const char *name;
  double rs_wind::*value;
};
constexpr WindKey kWindKeys[] = {{"speed", &rs_wind::speed}, {"direction", &rs_wind::direction}, {"turbulence", &rs_wind::turbulence}, {"gust", &rs_wind::gust},
                                 {"gust_every", &rs_wind::gust_every}, {"gust_duration", &rs_wind::gust_duration}, {"height", &rs_wind::height}, {"roughness", &rs_wind::roughness}};

// Koschmieder's law for fog: at the visibility 2 % of the contrast is left. For rain the
// law of Carbonneau, 1.076 * R^0.67 dB/km, and for dry snow that of ITU-R P.1814 at 905 nm,
// 5.5 * S^1.38 dB/km.
Air AirOf(const rs_weather &w, const ClimateNow *climate = nullptr) {
  Air a;
  if (climate && climate->given) a.kelvin = climate->ground, a.lapse = climate->lapse;
  a.rain = 1.076 * std::pow(w.rain, 0.67) / 4343, a.snow = 5.545 * std::pow(w.snow, 1.38) / 4343;
  a.extinction = (w.visibility > 0 ? 3.912 / w.visibility : 0) + a.rain + a.snow;
  a.radar = 1.13 * std::pow(w.rain, 0.72) / 1000;  // ITU-R P.838 at 77 GHz; dry snow, fog and dust take next to nothing
  return a;
}

// The same with what cameras for infrared light need.
Air Outside(const Snapshot &now) {
  Air a = AirOf(now.environment.weather, &now.climate);
  const auto &e = now.environment;
  std::copy(e.sun, e.sun + 3, a.sun);
  a.clouds = e.weather.clouds, a.wet = e.weather.wet, a.cover = e.weather.snow_cover, a.rate = e.weather.rain, a.humidity = e.humidity;
  a.wind = std::hypot(e.wind[0], e.wind[1]);
  a.showers = now.showers, a.lying = now.lying;
  return a;
}

constexpr char kTemperature[] = "robosim:temperature";
struct ClimateKey {
  const char *name;
  double ClimateSettings::*value;
  double least, most;
};
constexpr ClimateKey kClimateKeys[] = {{"ground", &ClimateSettings::ground, -80, 60},   {"lapse", &ClimateSettings::lapse, -20, 20},
                                       {"swing", &ClimateSettings::swing, 0, 40},       {"warmest", &ClimateSettings::warmest, 0, 24},
                                       {"hour", &ClimateSettings::hour, 0, 24},         {"day", &ClimateSettings::day, 10, 1e7},
                                       {"humidity", &ClimateSettings::humidity, 0, 1},  {"pressure", &ClimateSettings::pressure, 850, 1090},
                                       {"month", &ClimateSettings::month, 1, 12},        {"latitude", &ClimateSettings::latitude, -90, 90}};

// The sounds that somebody gave to things.
void KeepAll(const EntityComponentManager &ecm, const char *kind, const std::vector<std::string> &all_words) {
  const auto *world = ecm.Component<components::WorldSdf>(worldEntity(ecm));
  const auto all = world ? world->Data().Element() : nullptr;
  if (!all) return;
  while (all->HasElement(kind)) all->RemoveChild(all->FindElement(kind));
  for (const auto &one : all_words) {
    auto element = std::make_shared<sdf::Element>();
    element->SetName(kind);
    for (const Word &w : Words(one)) {
      element->AddAttribute(w.key, "string", w.text, false);
      element->GetAttribute(w.key)->SetFromString(w.text);
    }
    element->SetParent(all);
    all->InsertElement(element);
  }
}

// An element of ours in the world's own SDF, so that saving writes it; without values it goes away.
void KeepInWorld(const EntityComponentManager &ecm, const char *name, const std::vector<std::pair<std::string, std::string>> &values) {
  const auto *world = ecm.Component<components::WorldSdf>(worldEntity(ecm));
  const auto all = world ? world->Data().Element() : nullptr;
  if (!all) return;
  while (all->HasElement(name)) all->RemoveChild(all->FindElement(name));
  if (values.empty()) return;
  auto element = std::make_shared<sdf::Element>();
  element->SetName(name);
  for (const auto &[key, text] : values) {
    element->AddAttribute(key, "string", text, false);
    element->GetAttribute(key)->SetFromString(text);
  }
  element->SetParent(all);
  all->InsertElement(element);
}

// The words of one of our elements in the world file, as the services take them.
std::string WordsOfWorld(const EntityComponentManager &ecm, const char *name) {
  const auto *world = ecm.Component<components::WorldSdf>(worldEntity(ecm));
  const auto all = world ? world->Data().Element() : nullptr;
  if (!all || !all->HasElement(name)) return "";
  const auto from = all->FindElement(name);
  std::string out;
  for (size_t i = 0; i < from->GetAttributeCount(); ++i) {
    const auto a = from->GetAttribute(static_cast<unsigned>(i));
    if (a->GetSet()) out += a->GetKey() + "=\"" + a->GetAsString() + "\" ";
  }
  return out;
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
                    public ISystemReset,
                    public ISystemPreUpdate,
                    public ISystemPostUpdate {
 public:
  using Edit = std::function<void(EntityComponentManager &, SdfEntityCreator &)>;

  // Set by the stepping thread between updates, so it needs no lock.
  Edit edit;
  std::exception_ptr edit_error;
  Hands hands;
  Strips strips;
  Routes routes{[this](Entity model, double forward, double turning) {
                  const double linear[3] = {forward, 0, 0}, angular[3] = {0, 0, turning};
                  hands.Drive(model, linear, angular);
                },
                [this](Entity model, const double from[3], const double way[3], double far, Entity &what) { return AheadOf(model, from, way, far, what); }};
  Control control;
  Insight insight;
  bool weather_changed = true;
  // The wind may be set and asked for from other threads.
  mutable std::mutex wind_mutex;
  mutable WindClock wind;
  bool wind_changed = false;  // the world's SDF does not know it yet
  VideoHub video;  // outlives the cameras
  Batteries batteries;
  Radios radios{[this](const double from[3], const double way[3], double near, double far, bool leaves, const std::set<Entity> &without) { return RadioWay(from, way, near, far, leaves, without); }};
  Launchers launchers;
  Warmth warmth;
  MotorFaults motor_faults;
  Faults faults{[this](const Vec3 &from, const Vec3 &way) { return LookUp(from, way); }};
  Hearing hearing{[this](const Point &at, const Point &velocity) { return WeatherFor(at, velocity); }};
  const bool films_hear = (video.listen = [this](const std::string &microphone, uint64_t place) { return hearing.Line(microphone, place); }, true);
  mutable std::mutex climate_mutex;
  CloudClock clouds;  // under the same lock
  std::atomic<bool> clouds_changed{false};
  mutable ClimateClock climate;
  bool climate_changed = false;
  std::string world_folder;
  bool changed = false;  // the edit changed something that is read only with new entities
  std::string world_name;  // these two from the start on
  double step = 0.001;
  std::vector<sdf::Heightmap> recorded_grounds;  // when a recording plays
  std::optional<sdf::World> recorded_world;      // the same

  void Configure(const Entity &world, const std::shared_ptr<const sdf::Element> &,
                 EntityComponentManager &ecm, EventManager &events) override {
    events_ = &events;
    if (const auto *physics = ecm.Component<components::Physics>(world)) step = physics->Data().MaxStepSize();
    if (const auto *name = ecm.Component<components::Name>(world)) world_name = name->Data();
    if (!world_name.empty())
      tf_ = node_.Advertise<gz::msgs::Pose_V>("/world/" + world_name + "/tf");
  }

  // Without this Gazebo would never call PreUpdate again after a reset, whoever asks for one.
  void Reset(const UpdateInfo &, EntityComponentManager &) override {
    hands.Forget(), insight.Forget(), control.Forget();
    changed = weather_changed = true;
    {
      std::lock_guard lock(wind_mutex);
      wind.Restart();
    }
    climate_restarts_ = true;
  }

  // For other threads: runs in the next update, also while the world is paused.
  void Wish(std::function<void(EntityComponentManager &)> wish) {
    std::lock_guard lock(wishes_mutex_);
    wishes_.push_back(std::move(wish));
  }

  // Throws and changes nothing when a value is not valid.
  double sky_hour = 12;  // that the world file says; climate_mutex

  void SetClimate(const ClimateSettings &c) {
    std::lock_guard lock(climate_mutex);
    climate.Set(c, world_folder);
    climate_changed = true;
  }

  void SetWind(const rs_wind &w) {
    std::lock_guard lock(wind_mutex);
    wind.Set(w, world_folder);
    wind_changed = true;
  }

  void PreUpdate(const UpdateInfo &info, EntityComponentManager &ecm) override {
    if (recorded_world) {
      const Entity world = worldEntity(ecm);
      const auto *has = ecm.Component<components::WorldSdf>(world);
      if (world != kNullEntity && (!has || !has->Data().Element())) ecm.SetComponentData<components::WorldSdf>(world, *recorded_world);
    }
    BlowWind(info, ecm);
    hands.PreUpdate(info, ecm);
    launchers.PreUpdate(info, ecm);
    control.PreUpdate(info, ecm);
    insight.PreUpdate(ecm);
    if (edit) {
      try {
        SdfEntityCreator creator(ecm, *events_);
        edit(ecm, creator);
      } catch (...) {
        edit_error = std::current_exception();
      }
      edit = nullptr;
    }
    std::vector<std::function<void(EntityComponentManager &)>> wishes;
    {
      std::lock_guard lock(wishes_mutex_);
      wishes.swap(wishes_);
    }
    for (const auto &wish : wishes) wish(ecm);
    if (std::vector<std::string> sounds; hearing.Changed(sounds)) KeepAll(ecm, "robosim:sound", sounds);
    if (std::vector<std::string> ways; routes.Changed(ways)) KeepAll(ecm, "robosim:route", ways);
    if (std::vector<std::string> own, air, jammers; radios.Changed(own, air, jammers)) {
      KeepAll(ecm, "robosim:radio", own);
      KeepAll(ecm, "robosim:radio_air", air);
      KeepAll(ecm, "robosim:jammer", jammers);
    }
    MoveClimate(info, ecm);
    batteries.PreUpdate(info, ecm);
    motor_faults.PreUpdate(ecm);
    faults.PreUpdate(info, ecm);
    LookBelow(info, ecm);
  }

  void PostUpdate(const UpdateInfo &info, const EntityComponentManager &ecm) override {
    if (ecm.HasNewEntities() || ecm.HasEntitiesMarkedForRemoval() || entities_.empty() || changed)
      ReadScene(ecm);
    changed = false;
    hands.PostUpdate(info, ecm);
    routes.PostUpdate(info, ecm);
    strips.PostUpdate(info, ecm);
    control.PostUpdate(ecm);
    insight.PostUpdate(ecm);
    PublishTf(info, ecm);

    auto next = std::make_shared<Snapshot>();
    next->sim_time_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    next->scene_version = version_;
    if (const auto *physics = ecm.Component<components::Physics>(worldEntity(ecm)))
      next->requested_rtf = physics->Data().RealTimeFactor();
    next->scene = scene_;
    next->environment = ReadEnvironment(ecm);
    {
      std::lock_guard lock(climate_mutex);
      auto &e = next->environment;
      const ClimateNow &now = climate.Now();
      e.weather = climate.At(0, weather_);
      e.temperature = now.ground - kZeroCelsius, e.lapse = now.lapse * 1000, e.humidity = now.humidity;
      e.temperature_given = now.given, e.hour = climate.Hour();
      next->climate = now, next->asked = weather_;
      clouds.Out(e), next->showers = clouds.Falls();
      next->lying = climate.Ground(), e.ground_version = climate.GroundVersion();
      if (const double month = weather_.season > 0 ? weather_.season : climate.Settings().usual ? climate.Settings().month + 0.5 : 0; month > 0) GrassOf(month, climate.Latitude(), climate.Elevation(), e.grass), e.grass[1] = std::max(e.grass[1], dry_summer_ * DrySummer(month, climate.Latitude()));
    }
    next->environment.extinction = AirOf(next->environment.weather).extinction;
    SetSeason(next->environment.weather.season);
    std::copy(sun_way_, sun_way_ + 3, next->environment.sun);
    {
      std::lock_guard lock(wind_mutex);
      const WindNow &now = wind.Now();
      const auto other = now.on ? nullptr : ecm.Component<components::WorldLinearVelocity>(wind_entity_);
      const auto mean = other ? other->Data() : now.mean;
      for (int k = 0; k < 3; ++k) next->environment.wind[k] = mean[k];
      if (other && !info.paused) other_drift_ += mean * std::chrono::duration<double>(info.dt).count();
      for (int k = 0; k < 2; ++k) next->environment.wind_drift[k] = now.drift[k] + other_drift_[k];
    }
    Place(ecm);
    next->poses = places_;
    MoveActors(ecm, next->sim_time_ns * 1e-9, next->poses);
    MoveParticles(ecm, info.paused, next->sim_time_ns);
    if (Thunders(next->environment.weather)) {
      const Lightning l = LastLightning(next->sim_time_ns * 1e-9);
      auto &e = next->environment;
      if (l.any) e.lightning = static_cast<int32_t>(l.number), e.lightning_age = l.age, std::copy(l.at.begin(), l.at.end(), e.lightning_place);
    }
    if (!info.paused) {
      warmth.PostUpdate(info, ecm);
      Air outside = Outside(*next);
      outside.warm = warmth.Now();
      rays_.Update(next->sim_time_ns, next->poses, outside, [&] { return SmokeNow(); });
    }

    std::vector<rs_entity_pose> seeing;
    for (const auto &c : cameras_)
      if (c.depth || topics_.at(c.id)->Glass() || topics_.at(c.id)->Rolls()) seeing.push_back({c.id, ToPose(worldPose(c.id, ecm)), 0});
    {
      std::lock_guard lock(mutex_);
      if (!seen_poses_.empty() && next->sim_time_ns < seen_poses_.back().first) seen_poses_.clear();
      if (!seeing.empty()) seen_poses_.emplace_back(next->sim_time_ns, std::move(seeing));
      if (seen_poses_.size() > 500) seen_poses_.pop_front();
      latest_ = std::move(next);
    }
    hearing.Update(info, ecm);
    radios.PostUpdate(info, ecm);
  }

  // What stands between two antennas.
  Radios::Hit RadioWay(const double from[3], const double way[3], double near, double far, bool leaves, const std::set<Entity> &without) {
    Radios::Hit out{std::numeric_limits<double>::infinity(), false};
    const auto now = Latest();
    if (now->sim_time_ns <= 0) return out;
    std::lock_guard lock(roofs_mutex_);
    ReadyRoofs(now->scene);
    if (looked_ != now->sim_time_ns) roofs_->Move(now->poses), looked_ = now->sim_time_ns;
    const Vec3 o{from[0], from[1], from[2]}, d{way[0], way[1], way[2]};
    for (int i = 0; i < 64; ++i) {
      rs_id hit = 0;
      const double at = roofs_->Cast(o, d, near, far, &hit, leaves);
      if (!std::isfinite(at) || at >= far) return out;
      const auto top = tops_.find(hit);
      if (top == tops_.end() || !without.count(top->second)) return {at, earth_.count(hit) > 0};
      near = at + 0.02;
    }
    return out;
  }

  static bool Thunders(const rs_weather &w) { return w.rain >= 25 && w.clouds > 0.9; }

  // Leaves let some through.
  Sight LookUp(const Vec3 &from, const Vec3 &way) {
    const auto now = Latest();
    if (now->sim_time_ns <= 0) return Sight::kBlocked;  // the scene is not there yet; a receiver needs a moment as well
    std::lock_guard lock(roofs_mutex_);
    ReadyRoofs(now->scene);
    if (looked_ != now->sim_time_ns) roofs_->Move(now->poses), looked_ = now->sim_time_ns;
    if (std::isfinite(roofs_->Cast(from, way, 0, 3000, nullptr, false))) return Sight::kBlocked;
    return roofs_->Blocked(from, way, 3000) ? Sight::kLeaves : Sight::kOpen;
  }

  // How far a vehicle can drive that way. What rises gently is ground.
  double AheadOf(Entity model, const double from[3], const double way[3], double far, Entity &what) {
    const auto now = Latest();
    if (now->sim_time_ns <= 0) return far;
    std::lock_guard lock(roofs_mutex_);
    ReadyRoofs(now->scene);
    if (looked_ != now->sim_time_ns) roofs_->Move(now->poses), looked_ = now->sim_time_ns;
    const Vec3 o{from[0], from[1], from[2]}, d{way[0], way[1], way[2]};
    double near = 0;
    for (int i = 0; i < 24; ++i) {
      rs_id hit = 0;
      double facing = 1;
      const double at = roofs_->Cast(o, d, near, far, &hit, false, &facing);
      if (!std::isfinite(at)) break;
      const auto top = tops_.find(hit);
      if ((top == tops_.end() || top->second != model) && std::fabs(facing) > 0.35) {
        what = top == tops_.end() ? hit : top->second;
        return at;
      }
      near = at + 0.02;
    }
    return std::numeric_limits<double>::infinity();
  }

  // For the cushion of air under wings: fifty times a second near the ground, twice a second far above it.
  void LookBelow(const UpdateInfo &info, EntityComponentManager &ecm) {
    if (info.paused) return;
    const double now = std::chrono::duration<double>(info.simTime).count();
    ecm.Each<GroundBelowComponent>([&](const Entity &id, GroundBelowComponent *below) {
      auto &next = looks_below_[id];
      if (now < next && next - now < 1) return true;
      const auto at = worldPose(id, ecm).Pos();
      const double from[3] = {at.X(), at.Y(), at.Z()}, way[3] = {0, 0, -1};
      Entity what = kNullEntity;
      const double height = AheadOf(id, from, way, 200, what);
      below->Data().height = std::isfinite(height) ? height : 1e9;
      next = now + (below->Data().height < 20 ? 0.02 : 0.5);
      return true;
    });
  }

  // What rain and wind do at an ear.
  Weathering WeatherFor(const Point &at, const Point &velocity) {
    Weathering w;
    const auto now = Latest();
    w.time = now->sim_time_ns * 1e-9, w.storm = Thunders(now->environment.weather);
    {
      std::lock_guard lock(climate_mutex);
      w.rain = climate.At(at[2], now->asked).rain * now->showers.Share(at.data());
    }
    double blows[3];
    {
      std::lock_guard lock(wind_mutex);
      const auto v = wind.Now().on ? wind.At({at[0], at[1], at[2]}) : gz::math::Vector3d(now->environment.wind[0], now->environment.wind[1], now->environment.wind[2]);
      for (int k = 0; k < 3; ++k) blows[k] = v[k];
    }
    // Below a roof the rain is heard through it, and the wind stays outside. Asked a few times a second.
    auto &[place, since, covered] = roof_over_[std::hypot(velocity[0], velocity[1], velocity[2]) > 0 ? 1 : 0];
    const double moved = std::hypot(place[0] - at[0], place[1] - at[1], place[2] - at[2]);
    if (since < 0 || w.time < since || w.time - since > 1 || moved > 1) {
      if (w.rain > 0 || std::hypot(blows[0], blows[1]) > 0.5) {
        std::lock_guard lock(roofs_mutex_);
        ReadyRoofs(now->scene);
        roofs_->Move(now->poses);
        covered = std::isfinite(roofs_->Cast({at[0], at[1], at[2] + 0.5}, {0, 0, 1}, 0, 200, nullptr, false));
      }
      place = at, since = w.time;
    }
    if (covered) w.rain *= 0.08;
    double speed = 0;
    for (int k = 0; k < 3; ++k) speed += std::pow(blows[k] * (covered ? 0.15 : 1) - velocity[k], 2);
    w.wind = std::sqrt(speed);
    return w;
  }

  std::unique_ptr<ParticleSet> Particles(uint64_t seen) const {
    std::lock_guard lock(particles_mutex_);
    if (seen == particles_version_) return nullptr;
    auto out = std::make_unique<ParticleSet>();
    for (const auto &[id, e] : emitters_) e.Read(particles_time_ * 1e-9, *out);
    for (size_t i = 0; i < out->emitters.size(); ++i) out->emitters[i].count = out->particles[i].size(), out->emitters[i].particles = out->particles[i].data();
    out->view = {particles_version_, out->emitters.size(), out->emitters.data()};
    return out;
  }

  std::shared_ptr<const Snapshot> Latest() const {
    std::lock_guard lock(mutex_);
    return latest_;
  }

  void PublishImage(CameraTopics &topics, rs_image_format format, int64_t time, const void *pixels, size_t size, std::vector<uint8_t> *taken) {
    Haze haze{};
    std::shared_ptr<const Scene> scene;
    bool found = false;
    if (format == RS_IMAGE_RGB8) WetGlass(topics, time);
    if (format == RS_IMAGE_DEPTH32F) {
      // The picture was drawn a few steps ago.
      std::lock_guard lock(mutex_);
      for (auto at = seen_poses_.rbegin(); at != seen_poses_.rend() && !found; ++at)
        for (const auto &one : at->second)
          if (at->first <= time && one.id == topics.camera.id) haze.pose = one.pose, found = true;
      haze.air = AirOf(latest_->environment.weather), haze.air.showers = latest_->showers;
      if (found) haze.air = haze.air.Here(haze.pose.p);
      scene = latest_->scene;
    }
    if (found) {
      haze.smoke = SmokeAt(time);
      if (haze.air.extinction <= 0 && !haze.smoke) found = false;
    }
    if (!found) return topics.Publish(format, time, pixels, size, taken);
    std::lock_guard lock(roofs_mutex_);
    ReadyRoofs(scene);
    if (haze.air.rain > 0 || haze.air.snow > 0) roofs_->Move(Latest()->poses);
    haze.scene = roofs_.get();
    topics.Publish(format, time, pixels, size, taken, &haze);
  }

  // Before a colour picture of a camera with glass before it.
  void WetGlass(CameraTopics &topics, int64_t time) {
    if (!topics.Glass() && !topics.Rolls()) return;
    rs_pose now{}, before{};
    int64_t now_at = -1, before_at = -1;
    Turning turning{};
    bool turned = false;
    double rain = 0;
    Wetting wetting;
    std::shared_ptr<const Scene> scene;
    {
      std::lock_guard lock(mutex_);
      for (auto at = seen_poses_.rbegin(); at != seen_poses_.rend() && before_at < 0; ++at)
        for (const auto &one : at->second) {
          if (at->first > time || one.id != topics.camera.id) continue;
          if (now_at < 0) {
            now = one.pose, now_at = at->first;
            continue;
          }
          if (!turned && now_at - at->first >= 3'000'000) {
            const gz::math::Quaterniond a(one.pose.q[0], one.pose.q[1], one.pose.q[2], one.pose.q[3]), b(now.q[0], now.q[1], now.q[2], now.q[3]);
            const auto half = (a.Inverse() * b).Log();  // forwards, left, up
            const double per = 2 / ((now_at - at->first) * 1e-9);
            turning = {-half.Y() * per, -half.Z() * per, half.X() * per}, turned = true;
          }
          if (now_at - at->first >= 50'000'000) before = one.pose, before_at = at->first;
        }
      scene = latest_->scene;
    }
    topics.Turn(turning);
    if (!topics.Glass()) return;
    {
      std::lock_guard lock(climate_mutex);
      const double z = now_at >= 0 ? now.p[2] : 0;
      const rs_weather falls = climate.At(z, Latest()->asked);
      rain = falls.rain * (now_at >= 0 ? Latest()->showers.Share(now.p) : 1);  // flakes do not wet the glass
      // Fog is a cloud on the ground: the shorter the sight, the more water is in it (Kunkel 1984).
      if (falls.visibility > 0 && falls.visibility < 1000 && falls.snow <= 0) wetting.cloud = std::pow(3912 / falls.visibility / 144.7, 1 / 0.88);
      wetting.cold = kZeroCelsius - climate.Now().Kelvin(z);
    }
    if (now_at >= 0) {
      const auto turn = RotationOf(now.q);
      const Vec3 way = Rotate(turn, {1, 0, 0}), left = Rotate(turn, {0, 1, 0}), up = Rotate(turn, {0, 0, 1});
      wetting.down = {left[2], up[2]};  // gravity, right and down in the picture
      std::array<double, 3> speed{};  // through the air
      if (before_at >= 0)
        for (int k = 0; k < 3; ++k) speed[k] = (now.p[k] - before.p[k]) / ((now_at - before_at) * 1e-9);
      bool covered = false;
      if (rain > 0 || wetting.cloud > 0) {
        std::lock_guard lock(roofs_mutex_);
        ReadyRoofs(scene);
        roofs_->Move(Latest()->poses);
        // None below a roof; the drone or car that carries the camera is none.
        covered = std::isfinite(roofs_->Cast({now.p[0], now.p[1], now.p[2] + 0.5}, {0, 0, 1}, 0, 1000, nullptr, false));
      }
      if (!covered) {
        // The drops come along with the wind.
        std::lock_guard lock(wind_mutex);
        const auto blows = wind.At({now.p[0], now.p[1], now.p[2]});
        for (int k = 0; k < 2; ++k) speed[k] -= blows[k];
      } else {
        wetting.cloud = 0;
      }
      const auto along = [&](const Vec3 &axis) { return speed[0] * axis[0] + speed[1] * axis[1] + speed[2] * axis[2]; };
      wetting.air = {along(left), along(up), -along(way)};
      if (rain > 0 && !covered) RainHits(rain, {way[0], way[1], way[2]}, speed, wetting);
    }
    topics.Wet(wetting);
  }

  std::vector<std::shared_ptr<CameraTopics>> AllTopics() const {
    std::lock_guard lock(mutex_);
    std::vector<std::shared_ptr<CameraTopics>> all;
    for (const auto &[id, one] : topics_) all.push_back(one);
    std::sort(all.begin(), all.end(), [](const auto &a, const auto &b) { return a->Name() < b->Name(); });
    return all;
  }

  std::vector<std::shared_ptr<RaySensor>> InfraredCameras() const {
    std::lock_guard lock(mutex_);
    return infrared_;
  }

  // Null when there is no such camera (any more).
  std::shared_ptr<CameraTopics> Topics(rs_id camera) const {
    std::lock_guard lock(mutex_);
    const auto it = topics_.find(camera);
    return it == topics_.end() ? nullptr : it->second;
  }

 private:
  std::deque<std::pair<int64_t, std::vector<rs_entity_pose>>> seen_poses_;  // of cameras, under mutex_
  std::mutex roofs_mutex_;  // for those two
  void ReadyRoofs(const std::shared_ptr<const Scene> &scene) {
    if (roofs_ && roofs_scene_ == scene) return;
    roofs_ = std::make_unique<RayScene>(scene->visuals), roofs_scene_ = scene, looked_ = -1;
    std::unordered_map<Entity, Entity> up;
    for (const auto &e : scene->entities) up[e.id] = e.parent;
    tops_.clear(), earth_.clear();
    for (const auto &v : scene->visuals)
      if (v.shape == RS_SHAPE_PLANE || v.shape == RS_SHAPE_HEIGHTMAP) earth_.insert(v.id);
    for (const auto &e : scene->entities) {
      Entity top = e.id;
      for (auto at = up.find(top); at != up.end() && at->second; at = up.find(top)) top = at->second;
      tops_[e.id] = top;
    }
  }
  struct RoofOver {
    Point place{};
    double since = -1;
    bool covered = false;
  };
  RoofOver roof_over_[2];
  std::unordered_map<Entity, double> looks_below_;  // when again
  std::unordered_map<Entity, Entity> tops_;  // the model of each part
  std::set<rs_id> earth_;                    // planes and heightmaps
  int64_t looked_ = -1;
  std::unique_ptr<RayScene> roofs_;
  std::shared_ptr<const Scene> roofs_scene_;

  // Moves the wind on, and hangs it where the systems of the models look for it.
  void BlowWind(const UpdateInfo &info, EntityComponentManager &ecm) {
    std::lock_guard lock(wind_mutex);
    if (wind_entity_ == kNullEntity) {
      wind_entity_ = ecm.EntityByComponents(components::Wind());
      if (wind_entity_ == kNullEntity) return;
      const auto *world = ecm.Component<components::WorldSdf>(worldEntity(ecm));
      const auto all = world ? world->Data().Element() : nullptr;
      if (all && all->HasElement(kWind) && !wind_changed) try {
        rs_wind w = WindClock::Calm();
        const auto from = all->FindElement(kWind);
        for (const auto &[name, value] : kWindKeys)
          if (const auto text = from->GetAttribute(name); text && !text->Get(w.*value)) throw std::runtime_error(std::string("wind: not a valid ") + name);
        if (const auto text = from->GetAttribute("record")) std::snprintf(w.record, sizeof w.record, "%s", text->GetAsString().c_str());
        wind.Set(w, world_folder);
      } catch (const std::exception &e) {
        std::fprintf(stderr, "[robosim] %s\n", e.what());
      }
    }
    if (wind_changed) wind_changed = false, KeepWind(ecm);
    const bool was = wind.Now().on;
    const double passed = info.paused ? 0 : std::max(0.0, std::chrono::duration<double>(info.dt).count());
    const WindNow &now = wind.Step(std::chrono::duration<double>(info.simTime).count(), passed);
    ecm.SetComponentData<WindNowComponent>(wind_entity_, now);
    if (now.on) {  // for Gazebo's own systems, which know one wind for the whole world
      ecm.SetComponentData<components::WorldLinearVelocity>(wind_entity_, wind.At({0, 0, now.height}));
      blew_ = true;
    } else if (blew_ || was) {
      const auto *own = ecm.Component<components::WorldLinearVelocitySeed>(wind_entity_);
      ecm.SetComponentData<components::WorldLinearVelocity>(wind_entity_, own ? own->Data() : gz::math::Vector3d::Zero);
      blew_ = false;
    }
    if (!wind_topic_.Valid() && !world_name.empty()) wind_topic_ = node_.Advertise<gz::msgs::Vector3d>("/world/" + world_name + "/wind/now");
    if (info.paused || !wind_topic_.HasConnections() || (info.simTime >= last_wind_ && info.simTime - last_wind_ < std::chrono::milliseconds(100))) return;
    last_wind_ = info.simTime;
    const auto here = now.on ? wind.At({0, 0, now.height}) : ecm.Component<components::WorldLinearVelocity>(wind_entity_)->Data();
    gz::msgs::Vector3d out;
    out.mutable_header()->mutable_stamp()->CopyFrom(gz::msgs::Convert(info.simTime));
    out.set_x(here.X()), out.set_y(here.Y()), out.set_z(here.Z());
    wind_topic_.Publish(out);
  }

  void KeepWind(EntityComponentManager &ecm) {
    const rs_wind w = wind.Settings(), calm = WindClock::Calm();
    std::vector<std::pair<std::string, std::string>> values;
    if (w.speed > 0 || w.gust > 0 || w.record[0])
      for (const auto &[name, value] : kWindKeys) {
        if (w.*value == calm.*value && value != &rs_wind::speed) continue;
        std::ostringstream text;
        text << w.*value;
        values.emplace_back(name, text.str());
      }
    if (w.record[0]) values.emplace_back("record", w.record);
    KeepInWorld(ecm, kWind, values);
  }

  // The temperature goes on, and with it what falls and lies.
  void MoveClimate(const UpdateInfo &info, EntityComponentManager &ecm) {
    std::lock_guard lock(climate_mutex);
    const Entity world = worldEntity(ecm);
    const bool first = !climate_ready_;
    if (first) {
      climate_ready_ = true;
      if (const auto *origin = ecm.Component<components::SphericalCoordinates>(world))
        climate.SetPlace(origin->Data().ElevationReference(), origin->Data().LatitudeReference().Degree());
      if (const std::string words = WordsOfWorld(ecm, kTemperature); !words.empty()) try {
        climate.Set(ReadClimate(words, {}, nullptr), world_folder);
      } catch (const std::exception &e) {
        std::fprintf(stderr, "[robosim] temperature: %s\n", e.what());
      }
    }
    if (weather_changed) weather_changed = false, weather_ = ReadWeather(ecm), climate.SetGround(weather_);
    if (climate_restarts_.exchange(false)) climate.Restart(weather_);
    if (climate_changed) climate_changed = false, KeepClimate(ecm);
    const double passed = info.paused ? 0 : std::max(0.0, std::chrono::duration<double>(info.dt).count());
    const double now = std::chrono::duration<double>(info.simTime).count();
    ClimateNow air = climate.Step(now, passed, weather_);
    MoveClouds(ecm, first, now);
    climate.Lie(passed, weather_, clouds.Falls());
    air.water = weather_.rain > 0 || (weather_.visibility > 0 && weather_.visibility < 1000) ? 1 : weather_.snow > 0 ? 0.5 : 0;
    ecm.SetComponentData<ClimateNowComponent>(world, air);
    if (climate.Settings().sun) {
      double way[3];
      climate.SunWay(way);
      if (way[0] * sun_way_[0] + way[1] * sun_way_[1] + way[2] * sun_way_[2] < std::cos(0.0035)) TurnSun(ecm, {way[0], way[1], way[2]});  // 0.2 degrees
    }
    if (!temperature_topic_.Valid() && !world_name.empty()) temperature_topic_ = node_.Advertise<gz::msgs::Double>("/world/" + world_name + "/temperature/now");
    if (info.paused || !temperature_topic_.HasConnections() || (info.simTime >= last_temperature_ && info.simTime - last_temperature_ < std::chrono::milliseconds(500))) return;
    last_temperature_ = info.simTime;
    gz::msgs::Double out;
    SetTime(out.mutable_header(), std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count());
    out.set_data(climate.Now().ground - kZeroCelsius);
    temperature_topic_.Publish(out);
  }

  // With climate_mutex held.
  void MoveClouds(EntityComponentManager &ecm, bool first, double now) {
    if (first)
      if (const std::string words = WordsOfWorld(ecm, kClouds); !words.empty()) try {
        clouds.Set(words);
        if (clouds.Given()) weather_.clouds = clouds.Share();
      } catch (const std::exception &e) {
        std::fprintf(stderr, "[robosim] clouds: %s\n", e.what());
      }
    if (clouds_changed) clouds_changed = false, KeepInWorld(ecm, kClouds, clouds.Values());
    const ClimateSettings &c = climate.Settings();
    const rs_weather falling = climate.At(0, weather_);
    CloudTimes times;
    times.month = weather_.season > 0 ? weather_.season : c.given ? c.month + 0.5 : 7, times.hour = climate.Hour(), times.latitude = climate.Latitude();
    if (!c.given)
      if (const auto *scene = ecm.Component<components::Scene>(worldEntity(ecm)); scene && scene->Data().Sky()) times.hour = sky_hour = scene->Data().Sky()->Time();
    times.given = c.given, times.celsius = climate.Now().ground - kZeroCelsius, times.humidity = c.humidity;
    rs_wind blows;
    {
      std::lock_guard lock(wind_mutex);
      blows = wind.Settings();
    }
    clouds.Step(now, falling, times, blows);
  }

  void KeepClimate(EntityComponentManager &ecm) {
    const ClimateSettings &c = climate.Settings(), usual;
    std::vector<std::pair<std::string, std::string>> values;
    if (c.given) {
      for (const auto &key : kClimateKeys) {
        if (c.*key.value == usual.*key.value && key.value != &ClimateSettings::ground) continue;
        if (std::isnan(c.*key.value)) continue;
        std::ostringstream text;
        text << c.*key.value;
        values.emplace_back(key.name, text.str());
      }
      if (c.sun) values.emplace_back("sun", "yes");
      if (c.usual) values.emplace_back("usual", "yes");
      if (!c.record.empty()) values.emplace_back("record", c.record);
    }
    KeepInWorld(ecm, kTemperature, values);
  }

  bool climate_ready_ = false;
  std::atomic<bool> climate_restarts_{false};
  gz::transport::Node::Publisher temperature_topic_;
  std::chrono::steady_clock::duration last_temperature_{0};
  std::mutex wishes_mutex_;
  std::vector<std::function<void(EntityComponentManager &)>> wishes_;
  double sun_way_[3] = {0, 0, 0};  // where its light goes; 0 0 0 without one

 public:
  // Settings and a way to another temperature out of words; what is not said stays.
  struct Way {
    bool on = false;
    double to = 0, in = 60;
  };
  static ClimateSettings ReadClimate(const std::string &words, ClimateSettings c, Way *way) {
    int given = -1;  // counts wherever it stands
    bool usual = false, said = false, warm = false, swings = false;
    for (const Word &w : Words(words)) {
      warm = warm || w.key == "ground" || w.key == "record" || w.key == "to", swings = swings || w.key == "swing";
      const auto key = std::find_if(std::begin(kClimateKeys), std::end(kClimateKeys), [&](const ClimateKey &k) { return w.key == k.name; });
      if (key != std::end(kClimateKeys)) c.*(key->value) = w.Number(key->least, key->most), c.given = true;
      else if (w.key == "sun") c.sun = w.Yes(), c.given = true;
      else if (w.key == "record") c.record = w.text, c.given = true;
      else if (w.key == "usual") usual = w.Yes(), said = true;
      else if (w.key == "given") given = w.Yes();
      else if (way && w.key == "to") way->on = true, way->to = w.Number(-80, 60);
      else if (way && w.key == "in") way->in = w.Number(0, 1e7);
      else if (w.key == "now") continue;  // an answer can be given back
      else throw std::runtime_error("there is no " + w.key);
    }
    if (given >= 0) c.given = given;
    // Who says how warm it is does not want it to follow the season.
    if (warm && c.usual && !usual && !swings) c.swing = 0;
    if (said || warm || !c.given) c.usual = usual && c.given;
    return c;
  }

  // Finds the world's directional light and lets it shine along `way`, world frame.
  bool TurnSun(EntityComponentManager &ecm, const gz::math::Vector3d &way) {
    Entity sun = kNullEntity;
    ecm.Each<components::Light, components::ParentEntity>([&](const Entity &id, const auto *l, const auto *p) {
      if (l->Data().Type() != sdf::LightType::DIRECTIONAL || !ecm.Component<components::World>(p->Data())) return true;
      sun = id;
      return false;
    });
    if (sun == kNullEntity) return false;
    // The direction counts in the light's own frame.
    auto light = ecm.ComponentData<components::Light>(sun).value();
    light.SetDirection(ecm.ComponentData<components::Pose>(sun).value_or(gz::math::Pose3d::Zero).Rot().RotateVectorReverse(way.Normalized()));
    ecm.SetComponentData<components::Light>(sun, light);
    ecm.SetChanged(sun, components::Light::typeId, ComponentState::OneTimeChange);
    for (int k = 0; k < 3; ++k) sun_way_[k] = way.Normalized()[k];
    return true;
  }

 private:
  Entity wind_entity_ = kNullEntity;
  double dry_summer_ = 0;
  bool blew_ = false;
  gz::math::Vector3d other_drift_;
  gz::transport::Node::Publisher wind_topic_;
  std::chrono::steady_clock::duration last_wind_{0};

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

  // For the sensors; null without any.
  std::shared_ptr<const Smoke> SmokeNow() const {
    if (emitters_.empty()) return nullptr;
    auto smoke = std::make_shared<const Smoke>(*Particles(0));
    return smoke->Empty() ? nullptr : smoke;
  }

  // From any thread: as it was a little while ago.
  std::shared_ptr<const Smoke> SmokeAt(int64_t time) const {
    ParticleSet set;
    {
      std::lock_guard lock(particles_mutex_);
      for (const auto &[id, e] : emitters_) e.Read(time * 1e-9, set);
    }
    for (size_t i = 0; i < set.emitters.size(); ++i) set.emitters[i].count = set.particles[i].size(), set.emitters[i].particles = set.particles[i].data();
    auto smoke = std::make_shared<const Smoke>(set);
    return smoke->Empty() ? nullptr : smoke;
  }

  // What robosim adds to a <particle_emitter>, which Gazebo's message about it does not carry.
  static void ReadExtras(Entity id, const EntityComponentManager &ecm, Emitter &made) {
    const auto name = [&](Entity e) { return ecm.ComponentData<components::Name>(e).value_or(""); };
    const Entity link = ecm.ParentEntity(id);
    const auto *model = ecm.Component<components::ModelSdf>(ecm.ParentEntity(link));
    const auto root = model ? model->Data().Element() : nullptr;
    if (!root || !root->HasElement("link")) return;
    for (auto l = root->GetElement("link"); l; l = l->GetNextElement("link")) {
      if (l->Get<std::string>("name") != name(link) || !l->HasElement("particle_emitter")) continue;
      for (auto e = l->GetElement("particle_emitter"); e; e = e->GetNextElement("particle_emitter")) {
        if (e->Get<std::string>("name") != name(id)) continue;
        if (e->HasElement("robosim:raised_at")) made.RaisedAt(e->Get<double>("robosim:raised_at"));
        if (e->HasElement("robosim:jet")) made.Jet(e->Get<double>("robosim:jet"));
        return;
      }
    }
  }

  void MoveParticles(const EntityComponentManager &ecm, bool paused, int64_t time) {
    std::lock_guard lock(particles_mutex_);
    bool changed = false;
    if (ecm.HasNewEntities() || ecm.HasEntitiesMarkedForRemoval() || !particles_version_) {
      std::map<rs_id, Emitter> now;
      ecm.Each<components::ParticleEmitter>([&](const Entity &id, const auto *e) {
        const auto known = emitters_.find(id);
        if (known != emitters_.end()) now.insert(emitters_.extract(known));
        else {
          auto &made = now.try_emplace(id, id, e->Data(), std::hash<std::string>()(scopedName(id, ecm))).first->second;
          ReadExtras(id, ecm, made);
        }
        return true;
      });
      ecm.EachRemoved<components::ParticleEmitter>([&](const Entity &id, const auto *) {
        now.erase(id);
        return true;
      });
      emitters_ = std::move(now);
      changed = true;
    }
    const int64_t before = particles_time_;
    particles_time_ = time;
    for (auto &[id, e] : emitters_) {
      const auto *command = ecm.Component<components::ParticleEmitterCmd>(id);
      if (command && ecm.ComponentState(id, components::ParticleEmitterCmd::typeId) != ComponentState::NoChange) e.Change(command->Data());
      if (time < before) e.Clear();
      if (!paused && time > before) {
        const auto pose = worldPose(ecm.Component<components::ParentEntity>(id)->Data(), ecm);
        gz::math::Vector3d blows;
        if (e.InWind()) {
          std::lock_guard air(wind_mutex);
          const auto *own = wind.Now().on || wind_entity_ == kNullEntity ? nullptr : ecm.Component<components::WorldLinearVelocity>(wind_entity_);
          blows = wind.Now().on ? wind.At(pose.Pos()) : own ? own->Data() : blows;
        }
        e.Step(before * 1e-9, time * 1e-9, pose, blows);
      }
      changed |= time != before;
    }
    if (changed) ++particles_version_;
  }

  // An actor walks its path from its place in the world, unless a system moves it.
  void MoveActors(const EntityComponentManager &ecm, double seconds, std::vector<rs_entity_pose> &poses) const {
    for (const auto &a : actors_) {
      auto state = a.motion->At(seconds);
      const auto *name = ecm.Component<components::AnimationName>(a.id);
      const auto *time = ecm.Component<components::AnimationTime>(a.id);
      if (name && time) state.frame = a.motion->FrameOf(name->Data(), std::chrono::duration<double>(time->Data()).count()).value_or(state.frame);
      if (const auto *pose = ecm.Component<components::TrajectoryPose>(a.id)) state.pose = pose->Data();
      const auto from = worldPose(a.id, ecm), to = from * state.pose;
      poses[a.at].pose = ToPose(to), poses[a.at].frame = state.frame;
      for (const size_t part : a.parts) poses[part].pose = ToPose(to * from.Inverse() * worldPose(poses[part].id, ecm));
    }
  }

  void ReadActors(const EntityComponentManager &ecm) {
    std::unordered_map<rs_id, size_t> places;
    for (size_t i = 0; i < entities_.size(); ++i) places[entities_[i].id] = i;
    actors_.clear();
    for (size_t i = 0; i < entities_.size(); ++i) {
      if (entities_[i].kind != RS_ACTOR) continue;
      const rs_id id = entities_[i].id;
      auto &motion = motions_[id];
      if (!motion) {
        try {
          motion = std::make_shared<ActorMotion>(ecm.Component<components::Actor>(id)->Data(), [](const std::string &uri, const std::string &file) {
            return gz::common::findFile(asFullPath(uri, file));
          });
        } catch (const std::exception &e) {
          std::fprintf(stderr, "[robosim] actor %s: %s\n", entities_[i].name, e.what());
          motion = std::make_shared<ActorMotion>(sdf::Actor(), nullptr);
        }
      }
      if (motion->Frames()) {
        rs_visual v{};
        v.id = id;
        v.shape = RS_SHAPE_MESH;
        v.frames = motion->Frames();
        SetText(v.mesh, motion->Mesh());
        for (double &size : v.size) size = motion->Scale();
        visuals_.push_back(v);
      }
      actors_.push_back({id, i, motion, {}});
    }
    if (actors_.empty()) return;
    for (size_t i = 0; i < entities_.size(); ++i)
      for (rs_id at = entities_[i].parent; at;) {
        const auto up = places.find(at);
        if (up == places.end()) break;
        for (auto &a : actors_)
          if (a.id == at) a.parts.push_back(i);
        at = entities_[up->second].parent;
      }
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

  std::shared_ptr<const Marks> ReadRaySensors(const EntityComponentManager &ecm) {
    std::vector<RaySensorSpec> found;
    for (const auto &f : frames_) {
      const sdf::Sensor *sensor = nullptr;
      if (const auto *gpu = ecm.Component<components::GpuLidar>(f.id)) sensor = &gpu->Data();
      else if (const auto *cpu = ecm.Component<components::Lidar>(f.id)) sensor = &cpu->Data();
      else if (const auto *c = ecm.Component<components::SegmentationCamera>(f.id)) sensor = &c->Data();
      else if (const auto *c = ecm.Component<components::BoundingBoxCamera>(f.id)) sensor = &c->Data();
      else if (const auto *c = ecm.Component<components::ThermalCamera>(f.id)) sensor = &c->Data();
      else if (const auto *c = ecm.Component<components::CustomSensor>(f.id); c && CustomKind(c->Data())) sensor = &c->Data();
      if (!sensor || (!sensor->LidarSensor() && !sensor->CameraSensor() && sensor->Type() != sdf::SensorType::CUSTOM)) continue;
      const auto *step = ecm.Component<components::TemperatureLinearResolution>(f.id);
      found.push_back({f.id, *sensor, scopedName(f.id, ecm, "/"), f.name, step ? step->Data() : 0, &video});
    }
    auto marks = ReadMarks(ecm);
    rays_.SetScene(found, marks);
    std::lock_guard lock(mutex_);
    infrared_ = rays_.Cameras();
    return marks;
  }

  // Labels and temperatures stand at a visual or at something that holds it.
  std::shared_ptr<const Marks> ReadMarks(const EntityComponentManager &ecm) const {
    auto out = std::make_shared<Marks>();
    out->visuals = visuals_, out->lights = lights_, out->grounds = grounds_;
    if (const auto *air = ecm.Component<components::Atmosphere>(worldEntity(ecm))) out->temperature = air->Data().Temperature().Kelvin();
    std::map<uint32_t, uint32_t> count;  // of the instances with a label
    std::unordered_map<rs_id, uint32_t> instance;
    for (uint32_t i = 0; i < visuals_.size(); ++i) {
      Mark mark;
      if (const auto *retro = ecm.Component<components::LaserRetro>(visuals_[i].id)) mark.retro = retro->Data();
      for (Entity at = visuals_[i].id; at != kNullEntity; at = ecm.ParentEntity(at)) {
        if (const auto *label = ecm.Component<components::SemanticLabel>(at); label && !mark.owner && label->Data() < 256) {
          mark.owner = at, mark.label = static_cast<uint8_t>(label->Data());
          auto &n = instance[at];
          if (!n) n = ++count[mark.label];
          mark.instance = n;
        }
        if (ecm.Component<components::Actor>(at)) mark.person = true;
        if (mark.temperature > 0) continue;
        if (const auto *heat = ecm.Component<components::Temperature>(at)) mark.temperature = heat->Data().Kelvin();
        else if (const auto *range = ecm.Component<components::TemperatureRange>(at)) {
          mark.coldest = range->Data().min.Kelvin(), mark.hottest = range->Data().max.Kelvin();
          mark.temperature = (mark.coldest + mark.hottest) / 2;
          if (const auto *file = ecm.Component<components::SourceFilePath>(at)) mark.heat = file->Data();
        }
      }
      out->marks.push_back(mark);
      out->index[visuals_[i].id] = i;
    }
    return out;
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
      else if (const auto *found = ecm.Component<components::WideAngleCamera>(f.id))
        sensor = &found->Data(), c.color = 1;
      const sdf::Camera *lens = sensor ? sensor->CameraSensor() : nullptr;
      if (!lens) continue;
      auto &entry = topics[f.id];
      if (const auto old = topics_.find(f.id); old != topics_.end()) {
        entry = old->second;
      } else {
        c.id = f.id;
        entry = std::make_shared<CameraTopics>(c, *sensor, scopedName(f.id, ecm, "/"), f.name, &video);
      }
      cameras_.push_back(entry->Camera());
    }
    std::lock_guard lock(mutex_);
    topics_ = std::move(topics);
  }

  // Where everything is. A world has thousands of things that never move: those are looked at again only when their model was
  // put elsewhere, and one after the other, some in each step, in case that a part of one was.
  void Place(const EntityComponentManager &ecm) {
    const auto look = [&](size_t i) { places_[i] = {entities_[i].id, ToPose(worldPose(entities_[i].id, ecm)), 0}; };
    if (places_.size() != entities_.size()) {
      places_.assign(entities_.size(), {});
      for (size_t i = 0; i < entities_.size(); ++i) look(i);
    }
    for (const size_t i : restless_) look(i);
    ++turn_;
    for (size_t k = 0; k < standing_.size(); ++k) {
      Standing &s = standing_[k];
      const auto *pose = ecm.Component<components::Pose>(s.model);
      if (k % 32 != turn_ % 32 && pose && pose->Data() == s.pose) continue;
      if (pose) s.pose = pose->Data();
      for (const size_t i : s.parts) look(i);
    }
  }

  void SortStanding(const EntityComponentManager &ecm) {
    places_.clear(), restless_.clear(), standing_.clear();
    std::unordered_map<Entity, size_t> known;
    for (size_t i = 0; i < entities_.size(); ++i) {
      const Entity top = entities_[i].kind == RS_ACTOR ? kNullEntity : entities_[i].parent ? topLevelModel(entities_[i].id, ecm) : entities_[i].id;
      const auto *still = top == kNullEntity ? nullptr : ecm.Component<components::Static>(top);
      if (!still || !still->Data()) {
        restless_.push_back(i);
        continue;
      }
      const auto [at, fresh] = known.emplace(top, standing_.size());
      if (fresh) standing_.push_back({top, {}, {}});
      standing_[at->second].parts.push_back(i);
    }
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
            const auto *still = ecm.Component<components::Static>(topLevelModel(id, ecm));
            visuals_.back().still = still && still->Data();
            const auto *shadows = ecm.Component<components::CastShadows>(id);
            visuals_.back().cast_shadows = !shadows || shadows->Data();
            if (const auto *h = g->Data().HeightmapShape()) grounds_[id] = ToGround(*h, recorded_grounds);
          }
          return true;
        });
    ecm.Each<components::Light, components::Name, components::ParentEntity>(
        [&](const Entity &id, const auto *l, const auto *n, const auto *p) {
          if (add(id, n->Data(), p->Data(), RS_LIGHT)) lights_.push_back(ToLight(id, l->Data()));
          if (l->Data().Type() == sdf::LightType::DIRECTIONAL && ecm.Component<components::World>(p->Data())) {
            const auto way = worldPose(id, ecm).Rot().RotateVector(l->Data().Direction().Normalized());
            for (int k = 0; k < 3; ++k) sun_way_[k] = way[k];
          }
          return true;
        });
    ecm.Each<components::Sensor, components::Name, components::ParentEntity>(
        [&](const Entity &id, const auto *, const auto *n, const auto *p) {
          add(id, n->Data(), p->Data(), RS_SENSOR);
          return true;
        });
    ecm.Each<components::Actor, components::Name, components::ParentEntity>(
        [&](const Entity &id, const auto *, const auto *n, const auto *p) {
          add(id, n->Data(), p->Data(), RS_ACTOR);
          return true;
        });
    ReadActors(ecm);
    ReadFrames();
    routes.ReadScene(ecm);
    strips.ReadScene(ecm);
    // <robosim:dry_summer>0.9</robosim:dry_summer>: a land where no rain falls from June to September.
    const auto *written = ecm.Component<components::WorldSdf>(worldEntity(ecm));
    if (const auto all = written ? written->Data().Element() : nullptr; all && all->HasElement("robosim:dry_summer")) dry_summer_ = std::clamp(all->Get<double>("robosim:dry_summer"), 0.0, 1.0);
    warmth.ReadScene(ecm);
    radios.ReadScene(ecm);
    launchers.ReadScene(ecm);
    hearing.ReadScene(ecm);  // before the cameras: their films may have sound
    ReadCameras(ecm);
    SortStanding(ecm);
    scene_ = std::make_shared<Scene>(Scene{entities_, visuals_, lights_, cameras_, grounds_, ReadRaySensors(ecm)});
    ++version_;
  }

  EventManager *events_ = nullptr;
  std::vector<rs_entity> entities_;
  struct Standing {
    Entity model;
    gz::math::Pose3d pose;
    std::vector<size_t> parts;  // in entities_
  };
  std::vector<rs_entity_pose> places_;  // as entities_
  std::vector<size_t> restless_;        // in entities_
  std::vector<Standing> standing_;
  size_t turn_ = 0;
  std::vector<rs_visual> visuals_;
  std::vector<rs_light> lights_;
  std::map<rs_id, Ground> grounds_;
  std::vector<rs_camera> cameras_;
  std::vector<Frame> frames_;
  std::unordered_map<rs_id, std::shared_ptr<CameraTopics>> topics_;  // guarded by mutex_
  gz::transport::Node node_;
  gz::transport::Node::Publisher tf_;
  RaySensorSystem rays_;
  std::vector<std::shared_ptr<RaySensor>> infrared_;  // guarded by mutex_
  std::shared_ptr<const Scene> scene_ = std::make_shared<Scene>();
  std::chrono::steady_clock::duration last_tf_{0};
  rs_weather weather_{};
  struct Walker {
    rs_id id;
    size_t at;  // in entities_
    std::shared_ptr<const ActorMotion> motion;
    std::vector<size_t> parts;  // what it carries
  };
  std::vector<Walker> actors_;
  mutable std::mutex particles_mutex_;
  std::map<rs_id, Emitter> emitters_;
  int64_t particles_time_ = 0;
  uint64_t particles_version_ = 0;
  std::unordered_map<rs_id, std::shared_ptr<const ActorMotion>> motions_;  // ids are never used again
  uint64_t version_ = 0;
  mutable std::mutex mutex_;
  std::shared_ptr<const Snapshot> latest_ = std::make_shared<Snapshot>();
};

// The height of the lowest shape of a model at `at`, its joints as they are written.
double LowestPoint(const sdf::Model &model, const gz::math::Pose3d &at) {
  double lowest = INFINITY;
  const auto add = [&](const sdf::Geometry *g, const gz::math::Pose3d &pose) {
    gz::math::Vector3d lo, hi;
    if (g->BoxShape()) hi = g->BoxShape()->Size() / 2;
    else if (g->SphereShape()) hi = gz::math::Vector3d::One * g->SphereShape()->Radius();
    else if (g->CylinderShape()) hi.Set(g->CylinderShape()->Radius(), g->CylinderShape()->Radius(), g->CylinderShape()->Length() / 2);
    else if (g->MeshShape()) {
      const std::string file = FoundFile(asFullPath(g->MeshShape()->Uri(), g->MeshShape()->FilePath()));
      std::lock_guard lock(MeshMutex());
      const auto *mesh = file.empty() ? nullptr : gz::common::MeshManager::Instance()->Load(file);
      if (!mesh) return;
      lo = mesh->Min() * g->MeshShape()->Scale(), hi = mesh->Max() * g->MeshShape()->Scale();
    } else return;
    if (!g->MeshShape()) lo = -hi;
    for (int c = 0; c < 8; ++c)
      lowest = std::min(lowest, (at * pose).CoordPositionAdd({c & 1 ? lo.X() : hi.X(), c & 2 ? lo.Y() : hi.Y(), c & 4 ? lo.Z() : hi.Z()}).Z());
  };
  for (uint64_t i = 0; i < model.LinkCount(); ++i) {
    const sdf::Link *link = model.LinkByIndex(i);
    gz::math::Pose3d pose, own;
    if (!link->SemanticPose().Resolve(pose, "__model__").empty()) continue;
    for (uint64_t k = 0; k < link->VisualCount(); ++k)
      if (link->VisualByIndex(k)->SemanticPose().Resolve(own, link->Name()).empty()) add(link->VisualByIndex(k)->Geom(), pose * own);
    for (uint64_t k = 0; k < link->CollisionCount(); ++k)
      if (link->CollisionByIndex(k)->SemanticPose().Resolve(own, link->Name()).empty()) add(link->CollisionByIndex(k)->Geom(), pose * own);
  }
  return std::isfinite(lowest) ? lowest : at.Pos().Z();
}

// The systems that a world file loads itself. Loading them again would run them twice.
std::unordered_set<std::string> SystemsOf(const std::string &world_file) {
  std::unordered_set<std::string> found;
  tinyxml2::XMLDocument file;
  if (file.LoadFile(world_file.c_str()) != tinyxml2::XML_SUCCESS) {
    const std::string path = gz::sim::resolveSdfWorldFile(world_file);
    if (path.empty() || file.LoadFile(path.c_str()) != tinyxml2::XML_SUCCESS) return found;  // gz-sim will complain
  }
  const auto *root = file.RootElement();
  const auto *world = root ? root->FirstChildElement("world") : nullptr;
  for (const auto *p = world ? world->FirstChildElement("plugin") : nullptr; p; p = p->NextSiblingElement("plugin")) {
    std::string name = p->Attribute("name") ? p->Attribute("name") : "";
    const std::string old = "ignition::gazebo::";
    if (name.compare(0, old.size(), old) == 0) name = "gz::sim::" + name.substr(old.size());
    found.insert(name);
  }
  return found;
}

// SDF 1.12, which newer Gazebos write, differs from 1.11 only in how it describes the state of a world.
bool IsNewer(const tinyxml2::XMLElement *root) {
  const char *version = root ? root->Attribute("version") : nullptr;
  return version && std::string(version) == "1.12" && std::string(root->Name()) == "sdf";
}

// Makes 1.11 of it. Paths beside the file, when there is one, become absolute.
void MakeOlder(tinyxml2::XMLElement *root, const std::filesystem::path &folder) {
  root->SetAttribute("version", "1.11");
  bool states = false;
  const std::function<void(tinyxml2::XMLElement *)> visit = [&](tinyxml2::XMLElement *parent) {
    for (auto *e = parent->FirstChildElement(); e;) {
      auto *const next = e->NextSiblingElement();
      const std::string name = e->Name(), under = parent->Name();
      if ((name == "state" && under == "world") || (name == "model_state" && (under == "model" || under == "include"))) {
        parent->DeleteChild(e), states = true;
      } else if (name != "plugin") {
        const std::string text = e->GetText() && !e->FirstChildElement() ? gz::common::trimmed(e->GetText()) : "";
        std::error_code none;
        if (!folder.empty() && !text.empty() && text[0] != '/' && text.find("://") == std::string::npos &&
            text.find_first_of("/.") != std::string::npos && std::filesystem::exists(folder / text, none))
          e->SetText((folder / text).lexically_normal().c_str());
        visit(e);
      }
      e = next;
    }
  };
  visit(root);
  if (states) gzwarn << "The start state in this SDF 1.12 file is left out; everything starts at its pose, at rest.\n";
}

// A world in SDF 1.12 as a file that this Gazebo reads, there until the end of the block.
class OlderWorld {
 public:
  explicit OlderWorld(const std::string &world_file) : file_(world_file) {
    std::string path = world_file;
    tinyxml2::XMLDocument doc;
    if (doc.LoadFile(path.c_str()) != tinyxml2::XML_SUCCESS) {
      path = gz::sim::resolveSdfWorldFile(world_file);
      if (path.empty() || doc.LoadFile(path.c_str()) != tinyxml2::XML_SUCCESS) return;  // gz-sim will complain
    }
    if (!IsNewer(doc.RootElement())) return;
    const auto whole = std::filesystem::absolute(path);
    MakeOlder(doc.RootElement(), whole.parent_path());
    std::string name = (std::filesystem::temp_directory_path() / "robosim-XXXXXX").string();
    if (!mkdtemp(name.data())) throw std::runtime_error("cannot write to the folder for temporary files");
    folder_ = name;
    file_ = (folder_ / whole.filename()).string();
    if (doc.SaveFile(file_.c_str()) != tinyxml2::XML_SUCCESS) throw std::runtime_error("cannot write " + file_);
  }
  OlderWorld(const OlderWorld &) = delete;
  ~OlderWorld() {
    std::error_code none;
    if (!folder_.empty()) std::filesystem::remove_all(folder_, none);
  }
  const std::string &File() const { return file_; }

 private:
  std::string file_;
  std::filesystem::path folder_;
};

// Systems of ours with the names of Gazebo's lie in a folder beside this library that looks like an
// installed Gazebo. That is searched before GZ_SIM_SYSTEM_PLUGIN_PATH, where the real one goes.
// It happens while this library is loaded: later, threads of gz-transport read the environment,
// and changing it at the same time crashes now and then.
__attribute__((constructor)) void UseOwnSystems() {
  Dl_info self;
  if (std::getenv("GZ_SIM_INSTALL_PREFIX") || !dladdr(reinterpret_cast<void *>(&UseOwnSystems), &self) || !self.dli_fname) return;
  std::error_code none;
  const auto folder = std::filesystem::weakly_canonical(self.dli_fname, none).parent_path() / "gazebo";
  if (!std::filesystem::is_directory(folder, none)) return;
  const auto append = [](const char *name, const std::string &path) {
    const char *before = std::getenv(name);
    setenv(name, ((before && *before ? std::string(before) + ":" : "") + path).c_str(), 1);
  };
  append("GZ_SIM_SYSTEM_PLUGIN_PATH", gz::sim::getPluginInstallDir());
  for (const auto &arch : std::filesystem::directory_iterator(folder / "lib", none)) append("GZ_SIM_PHYSICS_ENGINE_PATH", (arch.path() / "gz-physics-7/engine-plugins").string());
  append("GZ_SIM_RESOURCE_PATH", gz::sim::getWorldInstallDir());  // for worlds by name, such as shapes.sdf
  setenv("GZ_SIM_INSTALL_PREFIX", folder.c_str(), 1);
}

class GzBackend : public Backend {
 public:
  GzBackend(const std::string &world_file, const std::string &server_config, const std::string &record_folder) {
    ServerConfig config;
    const std::filesystem::path recording = std::filesystem::path(world_file) / "state.tlog";
    const bool plays = std::filesystem::exists(recording);
    std::optional<OlderWorld> world;
    if (!plays) world.emplace(world_file);
    if (plays) {
      if (!record_folder.empty()) throw std::runtime_error("cannot record while a recording plays");
      // Nothing but the recorded states moves the world. LiDARs and cameras see it anew.
      config.SetLogPlaybackPath(std::filesystem::absolute(world_file).string());
    } else {
      if (!config.SetSdfFile(world->File())) throw std::runtime_error("cannot use world file: " + world_file);
      if (!record_folder.empty()) {
        if (std::filesystem::exists(record_folder)) throw std::runtime_error("the folder for the recording exists already: " + record_folder);
        config.SetUseLogRecord(true);
        config.SetLogRecordPeriod(std::chrono::milliseconds(4));
        config.SetLogRecordPath(std::filesystem::absolute(record_folder).string());
      }
    }
    if (const std::string engine = AskedPhysicsLibrary(); !engine.empty() && !plays) config.SetPhysicsEngine(engine);
    if (!server_config.empty()) {
      const auto plugins = parsePluginsFromFile(server_config);
      if (plugins.empty())
        throw std::runtime_error("no plugins found in server config: " + server_config);
      const auto known = plays ? std::unordered_set<std::string>() : SystemsOf(world_file);
      for (const auto &p : plugins)
        if (!known.count(p.Plugin().Name()) && (!plays || p.Plugin().Name() == "gz::sim::systems::SceneBroadcaster")) config.AddPlugin(p);
    }
    {
      // The server takes SIGINT and SIGTERM for itself and keeps them; they belong to the program that opens the world.
      struct sigaction before[2];
      ::sigaction(SIGINT, nullptr, &before[0]), ::sigaction(SIGTERM, nullptr, &before[1]);
      server_ = std::make_unique<Server>(config);
      ::sigaction(SIGINT, &before[0], nullptr), ::sigaction(SIGTERM, &before[1], nullptr);
    }
    scene_ = std::make_shared<SceneSystem>();
    scene_->world_folder = std::filesystem::absolute(world_file).parent_path().string();
    double recorded_step = 0.001;
    if (plays) scene_->recorded_grounds = RecordedGrounds(recording.string(), recorded_step, scene_->recorded_world);
    if (!server_->AddSystem(scene_).value_or(false) || !server_->AddSystem(std::make_shared<StaleContacts>()).value_or(false) ||
        !server_->AddSystem(std::make_shared<BareMeshes>()).value_or(false) || !server_->AddSystem(std::make_shared<LeanSdf>(plays)).value_or(false))
      throw std::runtime_error("gz-sim did not load the world: " + world_file);

    Step(0);
    name_ = scene_->world_name;
    // For programs without our interface; see docs/services.md.
    for (const char *what : {"wind", "weather", "clouds", "temperature", "video", "camera", "sound", "battery", "sensor", "motor", "map", "route", "radio", "launch", "push", "publish"}) {
      std::function<bool(const gz::msgs::StringMsg &, gz::msgs::StringMsg &)> answer = [this, what](const gz::msgs::StringMsg &ask, gz::msgs::StringMsg &reply) {
        try {
          reply.set_data(Tell(what, ask.data()));
        } catch (const std::exception &e) {
          reply.set_data(std::string("error: ") + e.what());
        }
        return true;
      };
      node_.Advertise("/world/" + name_ + "/" + what + "/set", answer);
    }
    // Gazebo plays a recording in steps of 1 ms, but things move only where a step was recorded: whatever moves would stand for
    // three of them and jump in the fourth. So it gets the steps of the recording.
    step_ns_ = std::llround(scene_->step * 1e9);
    if (plays) {
      step_ns_ = std::clamp<int64_t>(std::llround(recorded_step * 1e3), 1, 100) * 1'000'000;
      scene_->Wish([seconds = step_ns_ * 1e-9](EntityComponentManager &ecm) {
        const auto *now = ecm.Component<components::Physics>(worldEntity(ecm));
        if (!now) return;
        gz::msgs::Physics wanted = convert<gz::msgs::Physics>(now->Data());
        wanted.set_max_step_size(seconds);
        ecm.SetComponentData<components::PhysicsCmd>(worldEntity(ecm), wanted);
      });
      Step(0);
    }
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

  bool GetCamera(rs_id camera, rs_camera &out) const override {
    const auto topics = scene_->Topics(camera);
    if (topics) out = topics->Camera();
    return topics != nullptr;
  }

  bool CameraWanted(rs_id camera) const override {
    const auto topics = scene_->Topics(camera);
    return topics && topics->Wanted();
  }

  void PublishImage(rs_id camera, rs_image_format format, int64_t time, const void *pixels,
                    size_t size, std::vector<uint8_t> *taken) override {
    const auto topics = scene_->Topics(camera);
    if (!topics) throw std::runtime_error("no camera " + std::to_string(camera));
    scene_->PublishImage(*topics, format, time, pixels, size, taken);
  }

  void PublishSide(rs_id camera, uint32_t side, int64_t time, const void *rgb, size_t size, std::vector<uint8_t> *taken) override {
    const auto topics = scene_->Topics(camera);
    if (!topics) throw std::runtime_error("no camera " + std::to_string(camera));
    scene_->WetGlass(*topics, time);
    topics->PublishSide(side, time, rgb, size, taken);
  }

  std::shared_ptr<const CameraLook> Look(rs_id camera) const override {
    const auto topics = scene_->Topics(camera);
    return topics ? topics->Look() : nullptr;
  }

  std::shared_ptr<const Snapshot> Latest() const override { return scene_->Latest(); }
  std::unique_ptr<MarkerSet> Markers(uint64_t seen) const override {
    const auto now = scene_->Latest();
    return markers_.Get(seen, now->sim_time_ns, now->scene->entities);
  }
  std::unique_ptr<ParticleSet> Particles(uint64_t seen) const override { return scene_->Particles(seen); }
  Hands &ByHand() override { return scene_->hands; }
  Control &ByProgram() override { return scene_->control; }
  void Reset() override {
    if (!server_->Reset(0)) throw std::runtime_error("the world cannot be reset");
    // Gazebo reads the wish at the end of an update, goes back in the next one, and shows it in the one after.
    for (int i = 0; i < 3; ++i) Step(0);
    if (scene_->Latest()->sim_time_ns != 0) throw std::runtime_error("the world cannot be reset");
  }
  Insight &Inside() override { return scene_->insight; }
  const std::string &WorldName() const override { return name_; }
  int64_t StepSizeNs() const override { return step_ns_; }

  rs_id Spawn(const std::string &source, const std::string &name,
              const rs_pose &pose, std::string *note) override {
    auto at = FromPose(pose);
    const size_t start = source.find_first_not_of(" \t\r\n");
    if (start == std::string::npos) throw std::runtime_error("the model source is empty");
    std::string text = source;
    const std::string file = source.compare(0, 7, "file://") == 0 ? source.substr(7) : source;
    if (source[start] != '<' && IsRobotFile(file)) {
      text = ReadRobot(file, note);
    } else if (source[start] == '<') {
      text = PrepareRobot(source, "", note);
    } else {
      const std::string uri = source[start] == '/' ? "file://" + source : source;
      if (uri.find_first_of("<>&") != std::string::npos)
        throw std::runtime_error("not a valid model URI: " + source);
      text = "<sdf version='1.9'><include><uri>" + uri + "</uri></include></sdf>";
    }
    if (tinyxml2::XMLDocument doc; doc.Parse(text.c_str()) == tinyxml2::XML_SUCCESS && IsNewer(doc.RootElement())) {
      MakeOlder(doc.RootElement(), "");
      tinyxml2::XMLPrinter printer;
      doc.Print(&printer);
      text = printer.CStr();
    }
    sdf::Root root;
    sdf::ParserConfig later = sdf::ParserConfig::GlobalConfig();
    later.SetCalculateInertialConfiguration(sdf::ConfigureResolveAutoInertials::SKIP_CALCULATION_IN_LOAD);
    sdf::Errors errors = root.LoadSdfString(text, later);
    if (!errors.empty()) throw std::runtime_error(errors.front().Message());
    if (!root.Model()) throw std::runtime_error("the source contains no model");
    if (!at.IsFinite()) throw std::runtime_error("the place is not a number");
    CheckModel(*root.Model(), true);  // before masses are worked out from the shapes
    root.ResolveAutoInertials(errors, sdf::ParserConfig::GlobalConfig());
    if (!errors.empty()) throw std::runtime_error(errors.front().Message());
    CheckModel(*root.Model(), false);

    sdf::Model model = *root.Model();
    if (!name.empty()) model.SetName(name);
    if (source[start] != '<' && IsRobotFile(file)) at.Pos().Z() += std::max(0.0, at.Pos().Z() - LowestPoint(*root.Model(), at));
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
      // As it was written: sdformat's own way from the model back to a text would leave out our batteries, radios, lenses and routes.
      const auto written = source->Data().Element() ? source->Data().Element()->Clone() : source->Data().ToElement();
      written->GetAttribute("name")->Set(ecm.ComponentData<components::Name>(model).value_or(source->Data().Name()));
      text = "<sdf version='" SDF_PROTOCOL_VERSION "'>" + written->ToString("") + "</sdf>";
    });
    return text;
  }

  void SetSun(const double direction[3]) override {
    const gz::math::Vector3d way(direction[0], direction[1], direction[2]);
    if (!way.IsFinite() || way.Length() < 1e-9) throw std::runtime_error("the sun needs a direction");
    Apply([&](EntityComponentManager &ecm, SdfEntityCreator &) {
      if (!scene_->TurnSun(ecm, way)) throw std::runtime_error("this world has no sun");
      scene_->changed = true;
    });
  }

  struct WeatherKey {
    const char *name;
    double rs_weather::*value;
  };
  static constexpr WeatherKey kWeatherKeys[] = {{"visibility", &rs_weather::visibility}, {"rain", &rs_weather::rain}, {"clouds", &rs_weather::clouds},
                                                {"wet", &rs_weather::wet}, {"snow", &rs_weather::snow}, {"snow_cover", &rs_weather::snow_cover}, {"season", &rs_weather::season}};
  static void CheckWeather(const rs_weather &w) {
    for (const auto &[name, value] : kWeatherKeys)
      if (!std::isfinite(w.*value) || w.*value < 0) throw std::runtime_error(std::string("weather: not a valid ") + name);
    if (w.clouds > 1 || w.wet > 1 || w.snow_cover > 1) throw std::runtime_error("weather: clouds, wet and snow_cover go from 0 to 1");
    if (w.season && (w.season < 1 || w.season >= 13)) throw std::runtime_error("weather: season is a month with its share, 1 to 12.99, or 0");
  }
  // In the world's own SDF, so that saving writes it, and read back from there.
  void KeepWeather(EntityComponentManager &ecm, const rs_weather &w) {
    {
      std::lock_guard one(told_mutex_);
      told_at_ = -1;  // it stands in the world now
    }
    std::vector<std::pair<std::string, std::string>> values;
    for (const auto &[name, value] : kWeatherKeys) {
      std::ostringstream text;
      text << w.*value;
      values.emplace_back(name, text.str());
    }
    KeepInWorld(ecm, kWeather, values);
    scene_->weather_changed = true;
  }
  void SetWeather(const rs_weather &w) override {
    CheckWeather(w);
    Apply([&](EntityComponentManager &ecm, SdfEntityCreator &) { KeepWeather(ecm, w); });
  }

  void SetWind(const rs_wind &w) override {
    scene_->SetWind(w), sky_wind_ = false;
    Apply([](EntityComponentManager &, SdfEntityCreator &) {});
  }
  rs_wind Wind() const override {
    std::lock_guard lock(scene_->wind_mutex);
    return scene_->wind.Settings();
  }
  void Gust(double speed, double duration) override {
    std::lock_guard lock(scene_->wind_mutex);
    scene_->wind.Gust(speed, duration);
  }
  void WindAt(const double place[3], double out[3]) const override {
    std::lock_guard lock(scene_->wind_mutex);
    const auto at = scene_->wind.Now().on ? scene_->wind.At({place[0], place[1], place[2]})
                                          : gz::math::Vector3d(Latest()->environment.wind[0], Latest()->environment.wind[1], Latest()->environment.wind[2]);
    for (int k = 0; k < 3; ++k) out[k] = at[k];
  }
  void WindGraph(size_t points, float *speed, float *direction, double *span, double *now) const override {
    std::lock_guard lock(scene_->wind_mutex);
    scene_->wind.Graph(points, speed, direction, span, now);
  }

  uint32_t Strips(rs_strip *out, uint32_t most, uint64_t *version) const override { return scene_->strips.Read(out, most, version); }
  int ShowerMap(uint8_t *out) const override {
    const auto now = Latest();
    if (!now->showers.map) return 0;
    std::copy(now->showers.map->begin(), now->showers.map->end(), out);
    return 1;
  }

  int GroundMap(uint8_t *out) const override {
    const auto now = Latest();
    if (!now->lying) return 0;
    for (const auto &place : now->lying->places)
      for (const float share : place) *out++ = static_cast<uint8_t>(std::lround(share * 255));
    return 1;
  }

  void AirAt(const double place[3], rs_air *out) const override {
    const auto now = Latest();
    *out = {};
    out->wet = now->environment.weather.wet, out->snow_cover = now->environment.weather.snow_cover;
    if (now->lying) {
      const auto lies = now->lying->At(place[0], place[1]);
      out->wet = lies[0], out->snow_cover = lies[1];
    }
    const double z = place[2];
    out->temperature = now->climate.Kelvin(z) - kZeroCelsius, out->pressure = now->climate.Pressure(z), out->density = now->climate.Density(z);
    out->humidity = now->climate.humidity;
    {
      std::lock_guard lock(scene_->climate_mutex);
      const rs_weather w = scene_->climate.At(z, now->asked);
      const double share = now->showers.Share(place);
      out->rain = w.rain * share, out->snow = w.snow * share;
      rs_weather here = w;
      here.rain = out->rain, here.snow = out->snow;
      out->extinction = AirOf(here).extinction;
    }
    WindAt(place, out->wind);
  }

  // What the services /world/NAME/WHAT/set take and answer. An empty text only asks. Throws what is wrong.
  void Listen(const rs_pose &head, float *stereo, size_t frames) override { scene_->hearing.Listen(head, stereo, frames); }

  std::string Tell(const std::string &what, const std::string &text) override {
    if (what == "wind") return TellWind(text);
    if (what == "weather") return TellWeather(text);
    if (what == "clouds") return TellClouds(text);
    if (what == "temperature") return TellTemperature(text);
    if (what == "video") return scene_->video.Tell(text);
    if (what == "camera") return TellCamera(text);
    if (what == "map") return WriteMap(*Latest(), text);
    if (what == "route") return scene_->routes.Tell(text);
    if (what == "motor") return scene_->motor_faults.Tell(text);
    if (what == "battery") return scene_->batteries.Tell(text);
    if (what == "sensor") return scene_->faults.Tell(text);
    if (what == "radio") return scene_->radios.Tell(text);
    if (what == "launch") return scene_->launchers.Tell(text);
    if (what == "push") return scene_->hands.Push(text);
    if (what == "publish") return talk_.Tell(text);
    if (what == "sound") return scene_->hearing.Tell(text);
    throw std::runtime_error("there is nothing called " + what);
  }

  // "camera=NAME fov=40 k1=-0.2"; without a name it lists the cameras.
  std::string TellCamera(const std::string &text) {
    auto words = Words(text);
    std::string name;
    for (auto it = words.begin(); it != words.end();) {
      if (it->key == "camera") name = it->text, it = words.erase(it);
      else ++it;
    }
    std::vector<std::pair<std::string, std::function<std::string()>>> all;
    for (const auto &c : scene_->AllTopics()) all.emplace_back(c->Name(), [c, &words] { return c->Tell(words); });
    for (const auto &c : scene_->InfraredCameras()) all.emplace_back(c->Name(), [c, &words] { return c->Tell(words); });
    std::string names;
    std::vector<std::string> list;
    for (const auto &[own, tell] : all) {
      list.push_back(own);
      if (!own.empty()) names += (names.empty() ? "" : " ") + own;
    }
    if (name.empty() && words.empty()) return "cameras=\"" + names + "\"";
    const int one = Meant(list, name);
    if (one < 0) throw std::runtime_error("there is no camera " + name + (names.empty() ? "; this world has none" : "; there are: " + names));
    return all[one].second();
  }

  // "speed=6 direction=270 gust=4", "record=NAME" or "blow=8 for=3" (one gust now).
  std::string TellWind(const std::string &text) {
    rs_wind w = Wind();
    double blow = 0, during = 4;
    bool set = false;
    for (const Word &word : Words(text)) {
      if (word.key == "record") {
        if (word.text.size() >= sizeof w.record) throw std::runtime_error("wind: the name of the recording is too long");
        std::snprintf(w.record, sizeof w.record, "%s", word.text.c_str()), set = true;
      } else if (word.key == "blow") {
        blow = word.Number();
      } else if (word.key == "for") {
        during = word.Number();
      } else {
        const auto at = std::find_if(std::begin(kWindKeys), std::end(kWindKeys), [&](const WindKey &k) { return word.key == k.name; });
        if (at == std::end(kWindKeys)) throw std::runtime_error("wind: there is no " + word.key);
        w.*(at->value) = word.Number(), set = true;
      }
    }
    if (set) scene_->SetWind(w), sky_wind_ = false;
    if (blow != 0) Gust(blow, during);
    std::ostringstream out;
    w = Wind();
    for (const auto &[name, value] : kWindKeys) out << name << '=' << w.*value << ' ';
    out << "record=" << w.record;
    return out.str();
  }

  std::mutex told_mutex_;
  rs_weather told_{};      // the last weather in words, and the time of the world then
  int64_t told_at_ = -1;

  // "sky=partly_cloudy", "rain=4 clouds=1".
  std::string TellWeather(const std::string &text) {
    const auto now = Latest();
    rs_weather w = now->asked;
    if (now->climate.given) w = now->environment.weather, w.season = now->asked.season;
    // Two calls before the next step: the second goes on from the first.
    std::lock_guard one(told_mutex_);
    if (told_at_ == now->sim_time_ns) w = told_;
    const double fell = w.rain + w.snow;
    bool set = false, season = false, clouds = false, wet = false, cover = false;
    const Sky *sky = nullptr;
    auto words = Words(text);
    // The sky first, wherever it stands: it brings a whole weather, and what else is said changes that.
    std::stable_partition(words.begin(), words.end(), [](const Word &word) { return word.key == "sky"; });
    for (const Word &word : words) {
      set = true, season = season || word.key == "season", clouds = clouds || word.key == "clouds", wet = wet || word.key == "wet", cover = cover || word.key == "snow_cover";
      if (word.key == "sky") {
        const double month = w.season;
        sky = &SkyNamed(word.text), w = sky->weather, w.season = month;
        continue;
      }
      const auto at = std::find_if(std::begin(kWeatherKeys), std::end(kWeatherKeys), [&](const WeatherKey &k) { return word.key == k.name; });
      if (at == std::end(kWeatherKeys)) throw std::runtime_error("weather: there is no " + word.key);
      w.*(at->value) = word.key == "season" ? SeasonNamed(word.text) : word.Number();
    }
    if (set) {
      CheckWeather(w);
      // Rain and snow bring their clouds along. Who wants them out of a clear sky says so: "rain=4 clouds=0".
      const bool begins = !sky && !clouds && w.rain + w.snow > 0 && fell <= 0;
      if (begins) w.clouds = 1;
      {
        // A season is more than its leaves: temperature, humidity and sun follow it and the sky, unless somebody said how warm it is.
        std::lock_guard lock(scene_->climate_mutex);
        auto c = scene_->climate.Settings();
        if (season && w.season <= 0 && c.usual) {
          scene_->climate.Set({}, ""), scene_->climate_changed = true;  // no season any more
        } else if ((season && w.season > 0 && !c.given) || c.usual) {
          if (!c.given) c.hour = scene_->sky_hour;
          MakeUsual(c, w.season > 0 ? w.season : c.month + 0.5, scene_->climate.Latitude(), scene_->climate.Elevation(), w);
          scene_->climate.Set(c, ""), scene_->climate_changed = true;
        }
      }
      if (sky) {
        // Who asks for snow wants snow: the air gets cold enough. Who asks for rain in the frost gets snow.
        if (sky->weather.snow > 0 && now->climate.given && !scene_->climate.Settings().usual && now->environment.temperature > 0) {
          std::lock_guard lock(scene_->climate_mutex);
          auto c = scene_->climate.Settings();
          c.ground = -3, c.record.clear(), c.swing = 0;
          scene_->climate.Set(c, ""), scene_->climate_changed = true;
        }
        const std::string name = sky->name;
        const double blows = name == "storm" ? 11 : name == "blizzard" ? 12 : 0;
        if (blows > 0 && Wind().speed < blows && !Wind().record[0]) {
          rs_wind wind = Wind();
          if (!sky_wind_) before_sky_ = wind;
          wind.speed = blows, wind.gust = name == "storm" ? 8 : 6, wind.gust_every = 15;
          scene_->SetWind(wind), sky_wind_ = true;
        } else if (blows == 0 && sky_wind_.exchange(false)) {
          scene_->SetWind(before_sky_);  // the storm is over
        }
      }
      {
        std::lock_guard lock(scene_->climate_mutex);
        // Another sky brings its own clouds.
        if (scene_->clouds.Given() && (sky || begins || std::fabs(w.clouds - now->asked.clouds) > 1e-9)) scene_->clouds.Auto(), scene_->clouds_changed = true;
      }
      scene_->Wish([this, w, wet, cover](EntityComponentManager &ecm) {
        KeepWeather(ecm, w);
        std::lock_guard lock(scene_->climate_mutex);
        scene_->climate.Everywhere(wet, cover);
      });
      told_ = w, told_at_ = now->sim_time_ns;
    }
    std::ostringstream out;
    out << "sky=" << (sky ? sky->name : NameOfSky(w)) << ' ';
    for (const auto &[name, value] : kWeatherKeys) out << name << '=' << std::round(w.*value * 1000) / 1000 << ' ';
    const double all = w.rain + w.snow;
    double share = all > 0 ? w.snow / all : 0;
    {
      std::lock_guard lock(scene_->climate_mutex);
      if (scene_->climate.Settings().given) {
        if (set) scene_->climate.Step(now->sim_time_ns * 1e-9, 0, w);  // the answer counts with the new air
        share = SnowShare(scene_->climate.Now(), 0);
      }
    }
    out << "falls=" << (all <= 0 ? "nothing" : share >= 1 ? "snow" : share <= 0 ? "rain" : "both");
    {
      std::lock_guard lock(scene_->climate_mutex);
      const auto &c = scene_->climate.Settings();
      const std::string odd = Unusual(w, w.season > 0 ? w.season : c.given ? c.month + 0.5 : 4, scene_->climate.Latitude(), c.given ? c.ground : 15);
      if (!odd.empty()) out << " unusual=" << Quoted(odd);
    }
    out << " skies=\"";
    for (const Sky &s : Skies()) out << (&s == &Skies().front() ? "" : " ") << s.name;
    out << '"';
    return out.str();
  }

  // "cumulus_mediocris=0.4 cirrus_uncinus=0.3", "auto=yes", "pattern=3".
  std::string TellClouds(const std::string &text) {
    const auto now = Latest();
    std::lock_guard lock(scene_->climate_mutex);
    if (!text.empty()) {
      scene_->clouds.Set(text), scene_->clouds_changed = true;
      if (scene_->clouds.Given()) {
        rs_weather w = now->asked;
        w.clouds = std::round(scene_->clouds.Share() * 1000) / 1000;
        scene_->Wish([this, w](EntityComponentManager &ecm) { KeepWeather(ecm, w); });
      }
    }
    return scene_->clouds.Tell();
  }

  // "ground=-5", "ground=8 swing=6 day=600 sun=yes", "to=-5 in=120", "record=NAME" or "given=no".
  std::string TellTemperature(const std::string &text) {
    ClimateSettings c;
    {
      std::lock_guard lock(scene_->climate_mutex);
      c = scene_->climate.Settings();
      if (!c.given) c.ground = std::round((scene_->climate.Now().ground - kZeroCelsius) * 10) / 10;
    }
    if (!text.empty()) {
      SceneSystem::Way way;
      c = SceneSystem::ReadClimate(text, c, &way);
      if (way.on && c.given) {
        std::lock_guard lock(scene_->climate_mutex);
        auto now = scene_->climate.Settings();
        if (!now.given) {  // from what it is
          now.given = true, now.ground = c.ground;
          scene_->climate.Set(now, "");
        }
        scene_->climate.Go(way.to, way.in), scene_->climate_changed = true;
      } else if (way.on) {
        c.given = true;
        const double to = way.to;
        std::lock_guard lock(scene_->climate_mutex);
        scene_->climate.Go(to, way.in), scene_->climate_changed = true;
      } else {
        if (c.usual) {
          const rs_weather w = Latest()->asked;
          std::lock_guard lock(scene_->climate_mutex);
          c.given = true, MakeUsual(c, w.season > 0 ? w.season : c.month + 0.5, scene_->climate.Latitude(), scene_->climate.Elevation(), w);
        }
        scene_->SetClimate(c);
      }
    }
    std::lock_guard lock(scene_->climate_mutex);
    if (!text.empty()) scene_->climate.Step(Latest()->sim_time_ns * 1e-9, 0, Latest()->asked);
    return scene_->climate.Tell();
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

  gz::transport::Node node_;
  Talk talk_;
  std::unique_ptr<Server> server_;
  std::shared_ptr<SceneSystem> scene_;
  std::atomic<bool> sky_wind_{false};  // a stormy sky brought the wind
  rs_wind before_sky_{};
  MarkerBoard markers_;
  std::string name_;
  int64_t step_ns_ = 1'000'000;
  std::atomic<bool> paused_{false};
};

}  // namespace

std::unique_ptr<Backend> MakeGzBackend(const std::string &world_file,
                                       const std::string &server_config, const std::string &record_folder) {
  return std::make_unique<GzBackend>(world_file, server_config, record_folder);
}

}  // namespace robosim

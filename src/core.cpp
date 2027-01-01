#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <exception>
#include <mutex>
#include <stdexcept>

#include "backend.hpp"
#include "change.hpp"
#include "walls.hpp"
#include "dataset.hpp"
#include "moments.hpp"
#include "rays.hpp"
#include "parts.hpp"
#include "settings.hpp"
#include "terrain.hpp"
#include "thread.hpp"
#include "views.hpp"

struct rs_world {
  std::unique_ptr<robosim::Backend> backend;
  robosim::Steps steps;  // the last ones, for rs_poses_at
  robosim::WindowClock window;
  // For rs_raycast; rebuilt when the scene changes.
  mutable std::mutex rays_mutex;
  mutable std::shared_ptr<const robosim::Scene> rays_scene;
  mutable std::unique_ptr<robosim::RayScene> rays;

  // With the mutex held.
  void ReadyRays(const robosim::Snapshot &now) const {
    if (rays_scene != now.scene) {
      rays = std::make_unique<robosim::RayScene>(now.scene->visuals);
      rays_scene = now.scene;
    }
    rays->Move(now.poses);
  }

  // Views may outlive the world.
  std::shared_ptr<std::atomic<int64_t>> clock = std::make_shared<std::atomic<int64_t>>(0);

  // Made and ended by rs_collect; the calls that use it hold a share.
  std::shared_ptr<robosim::Collector> collector;
  mutable std::mutex collector_mutex;
  std::atomic<double> collect_trees{0};
  std::shared_ptr<robosim::Collector> Collecting() const {
    std::lock_guard lock(collector_mutex);
    return collector;
  }

  explicit rs_world(std::unique_ptr<robosim::Backend> b) : backend(std::move(b)) {}
};

struct rs_view {
  robosim::View view;
};

namespace {
// rs_heightmap is the first member, so the public pointer is also the owner's.
struct OwnedHeightmap {
  rs_heightmap view{};
  std::shared_ptr<const robosim::Heights> heights;
  std::vector<rs_ground_layer> layers;
};

template <typename T>
size_t Copy(const std::vector<T> &from, T *out, size_t capacity) {
  if (out) std::copy_n(from.begin(), std::min(capacity, from.size()), out);
  return from.size();
}

void SetError(char *err, size_t size, const char *text) {
  if (err && size) std::snprintf(err, size, "%s", text);
}

// Runs an edit; returns false and fills err when it throws.
template <typename F>
bool Try(char *err, size_t size, F &&edit) {
  robosim::PrepareThread();
  try {
    edit();
    return true;
  } catch (const std::exception &e) {
    SetError(err, size, e.what());
  } catch (...) {
    SetError(err, size, "unknown error");
  }
  return false;
}
}  // namespace

// No exception may cross this boundary.
namespace {
template <typename F>
size_t Text(char *out, size_t capacity, char *err, size_t size, F &&make) {
  size_t length = 0;
  Try(err, size, [&] {
    const std::string text = make();
    if (out && capacity) std::snprintf(out, capacity, "%s", text.c_str());
    length = text.size();
  });
  return length;
}
std::string Given(const char *text) {
  if (!text) throw std::runtime_error("a text is required");
  return text;
}
}  // namespace

extern "C" {

uint32_t rs_abi_version(void) { return RS_ABI_VERSION; }

rs_world *rs_open(const rs_config *config, char *err, size_t err_size) {
  robosim::PrepareThread();
  if (!config || config->abi_version != RS_ABI_VERSION) {
    SetError(err, err_size, "ABI version mismatch between host and core");
    return nullptr;
  }
  if (!config->world_file) {
    SetError(err, err_size, "world_file is required");
    return nullptr;
  }
  try {
    auto backend = robosim::MakeGzBackend(
        config->world_file, config->server_config ? config->server_config : "",
        config->record_folder ? config->record_folder : "");
    return new rs_world{std::move(backend)};
  } catch (const std::exception &e) {
    SetError(err, err_size, e.what());
  } catch (...) {
    SetError(err, err_size, "unknown error");
  }
  return nullptr;
}

void rs_close(rs_world *world) {
  robosim::PrepareThread();
  delete world;
}

int rs_step(rs_world *world, uint32_t steps) {
  robosim::PrepareThread();
  try {
    const auto keep = [&] { world->steps.Add(world->backend->Latest()); };
    if (steps == 0) world->backend->Step(0), keep();
    for (uint32_t i = 0; i < steps; ++i) {
      world->backend->Step(1), keep();
      if (world->backend->Paused()) break;
    }
    *world->clock = world->backend->Latest()->sim_time_ns;
    return 0;
  } catch (const std::exception &e) {
    std::fprintf(stderr, "[robosim] step failed: %s\n", e.what());
  } catch (...) {
    std::fprintf(stderr, "[robosim] step failed\n");
  }
  return -1;
}

rs_id rs_spawn(rs_world *w, const char *source, const char *name, const rs_pose *pose,
               char *err, size_t size) {
  const rs_pose origin{{0, 0, 0}, {1, 0, 0, 0}};
  rs_id id = 0;
  std::string note;
  Try(err, size, [&] {
    if (!source) throw std::runtime_error("source is required");
    id = w->backend->Spawn(source, name ? name : "", pose ? *pose : origin, &note);
  });
  if (id && err && size) std::snprintf(err, size, "%s", note.c_str());
  return id;
}
int rs_remove(rs_world *w, rs_id model, char *err, size_t size) {
  return Try(err, size, [&] { w->backend->Remove(model); }) ? 0 : -1;
}
int rs_set_pose(rs_world *w, rs_id model, const rs_pose *pose, char *err, size_t size) {
  return Try(err, size, [&] {
    if (!pose) throw std::runtime_error("pose is required");
    w->backend->SetPose(model, *pose);
  }) ? 0 : -1;
}
size_t rs_model_sdf(rs_world *w, rs_id model, char *out, size_t capacity, char *err, size_t size) {
  size_t length = 0;
  Try(err, size, [&] {
    const std::string text = w->backend->ModelSdf(model);
    if (out && capacity) std::snprintf(out, capacity, "%s", text.c_str());
    length = text.size();
  });
  return length;
}
size_t rs_change_sdf(const char *sdf, const rs_change *change, char *out, size_t capacity, char *err, size_t size) {
  size_t length = 0;
  Try(err, size, [&] {
    if (!sdf || !change) throw std::runtime_error("text and change are required");
    const std::string text = robosim::ChangeSdf(sdf, *change);
    if (out && capacity) std::snprintf(out, capacity, "%s", text.c_str());
    length = text.size();
  });
  return length;
}
size_t rs_walls_sdf(const char *words, char *out, size_t capacity, char *err, size_t size) {
  size_t length = 0;
  Try(err, size, [&] {
    if (!words) throw std::runtime_error("words are required");
    const std::string text = robosim::WallsSdf(words);
    if (out && capacity) std::snprintf(out, capacity, "%s", text.c_str());
    length = text.size();
  });
  return length;
}
size_t rs_walls_words(const char *sdf, char *out, size_t capacity) {
  const std::string text = sdf ? robosim::WallsWords(sdf) : "";
  if (out && capacity) std::snprintf(out, capacity, "%s", text.c_str());
  return text.size();
}
size_t rs_settings(const char *sdf, rs_setting *out, size_t capacity, char *err, size_t size) {
  size_t count = 0;
  Try(err, size, [&] {
    if (!sdf) throw std::runtime_error("a text is required");
    count = Copy(robosim::Settings(sdf), out, capacity);
  });
  return count;
}
size_t rs_set_setting(const char *sdf, const char *path, const char *value, char *out, size_t capacity, char *err, size_t size) {
  size_t length = 0;
  Try(err, size, [&] {
    if (!sdf || !path || !value) throw std::runtime_error("text, path and value are required");
    const std::string text = robosim::SetSetting(sdf, path, value);
    if (out && capacity) std::snprintf(out, capacity, "%s", text.c_str());
    length = text.size();
  });
  return length;
}
size_t rs_parts(const char *sdf, rs_part *out, size_t capacity, char *err, size_t size) {
  size_t count = 0;
  Try(err, size, [&] { count = Copy(robosim::Parts(Given(sdf)), out, capacity); });
  return count;
}
size_t rs_part_settings(const char *sdf, const char *path, rs_setting *out, size_t capacity, char *err, size_t size) {
  size_t count = 0;
  Try(err, size, [&] { count = Copy(robosim::PartSettings(Given(sdf), Given(path)), out, capacity); });
  return count;
}
size_t rs_part_sdf(const char *sdf, const char *path, char *out, size_t capacity, char *err, size_t size) {
  return Text(out, capacity, err, size, [&] { return robosim::PartText(Given(sdf), Given(path)); });
}
size_t rs_add_part(const char *sdf, const char *path, const char *part, char *out, size_t capacity, char *err, size_t size) {
  return Text(out, capacity, err, size, [&] { return robosim::AddPart(Given(sdf), Given(path), Given(part)); });
}
size_t rs_remove_part(const char *sdf, const char *path, char *out, size_t capacity, char *err, size_t size) {
  return Text(out, capacity, err, size, [&] { return robosim::RemovePart(Given(sdf), Given(path)); });
}
int rs_set_sun(rs_world *w, const double direction[3], char *err, size_t size) {
  return Try(err, size, [&] { w->backend->SetSun(direction); }) ? 0 : -1;
}
int rs_set_weather(rs_world *w, const rs_weather *weather, char *err, size_t size) {
  return Try(err, size, [&] {
    if (!weather) throw std::runtime_error("the weather is required");
    w->backend->SetWeather(*weather);
  }) ? 0 : -1;
}
int rs_set_wind(rs_world *w, const rs_wind *wind, char *err, size_t size) {
  return Try(err, size, [&] {
    if (!wind) throw std::runtime_error("the wind is required");
    w->backend->SetWind(*wind);
  }) ? 0 : -1;
}
void rs_get_wind(const rs_world *w, rs_wind *out) { *out = w->backend->Wind(); }
int rs_gust(rs_world *w, double speed, double duration, char *err, size_t size) {
  return Try(err, size, [&] { w->backend->Gust(speed, duration); }) ? 0 : -1;
}
void rs_wind_at(const rs_world *w, const double place[3], double out[3]) { robosim::PrepareThread(); w->backend->WindAt(place, out); }
void rs_wind_graph(const rs_world *w, uint32_t points, float *speed, float *direction, double *span, double *now) {
  w->backend->WindGraph(points, speed, direction, span, now);
}
uint32_t rs_strips(const rs_world *w, rs_strip *out, uint32_t most, uint64_t *version) { robosim::PrepareThread(); return w->backend->Strips(out, most, version); }
int rs_shower_map(const rs_world *w, uint8_t *out) { robosim::PrepareThread(); return w->backend->ShowerMap(out); }
int rs_ground_map(const rs_world *w, uint8_t *out) { robosim::PrepareThread(); return w->backend->GroundMap(out); }
void rs_air_at(const rs_world *w, const double place[3], rs_air *out) { robosim::PrepareThread(); w->backend->AirAt(place, out); }
void rs_listen(rs_world *w, const rs_pose *head, float *stereo, size_t frames) { robosim::PrepareThread(); w->backend->Listen(*head, stereo, frames); }
int rs_tell(rs_world *w, const char *what, const char *words, char *answer, size_t size) {
  std::string told;
  if (!Try(answer, size, [&] {
        if (!what) throw std::runtime_error("what to set is required");
        told = w->backend->Tell(what, words ? words : "");
      }))
    return -1;
  SetError(answer, size, told.c_str());
  return 0;
}
int rs_save(rs_world *w, const char *path, char *err, size_t size) {
  return Try(err, size, [&] {
    if (!path) throw std::runtime_error("path is required");
    w->backend->Save(path);
  }) ? 0 : -1;
}

void rs_set_paused(rs_world *w, int paused) { w->backend->SetPaused(paused != 0); }
int rs_paused(const rs_world *w) { return w->backend->Paused(); }
double rs_requested_rtf(const rs_world *w) { return w->backend->Latest()->requested_rtf; }
const char *rs_world_name(const rs_world *w) { return w->backend->WorldName().c_str(); }
int64_t rs_sim_time_ns(const rs_world *w) { return w->backend->Latest()->sim_time_ns; }
int64_t rs_step_size_ns(const rs_world *w) { return w->backend->StepSizeNs(); }
uint64_t rs_scene_version(const rs_world *w) { return w->backend->Latest()->scene_version; }

size_t rs_entities(const rs_world *w, rs_entity *out, size_t capacity) {
  return Copy(w->backend->Latest()->scene->entities, out, capacity);
}
size_t rs_visuals(const rs_world *w, rs_visual *out, size_t capacity) {
  return Copy(w->backend->Latest()->scene->visuals, out, capacity);
}
size_t rs_lights(const rs_world *w, rs_light *out, size_t capacity) {
  return Copy(w->backend->Latest()->scene->lights, out, capacity);
}
size_t rs_cameras(const rs_world *w, rs_camera *out, size_t capacity) {
  return Copy(w->backend->Latest()->scene->cameras, out, capacity);
}
int rs_get_camera(const rs_world *w, rs_id camera, rs_camera *out) {
  robosim::PrepareThread();
  return w->backend->GetCamera(camera, *out) ? 0 : -1;
}
int rs_camera_wanted(const rs_world *w, rs_id camera) {
  robosim::PrepareThread();
  const auto collector = w->Collecting();
  const bool mine = collector && collector->Wants(camera);
  return w->backend->CameraWanted(camera) || mine;
}
int rs_publish_image(rs_world *w, rs_id camera, int32_t format, int64_t time, const void *pixels,
                     size_t bytes, char *err, size_t size) {
  return Try(err, size, [&] {
    if (!pixels) throw std::runtime_error("pixels are required");
    const auto collector = w->Collecting();
    std::vector<uint8_t> taken;
    w->backend->PublishImage(camera, static_cast<rs_image_format>(format), time, pixels, bytes, collector ? &taken : nullptr);
    if (!taken.empty()) collector->Take(camera, time, std::move(taken), w->backend->Look(camera));
  }) ? 0 : -1;
}
int rs_publish_side(rs_world *w, rs_id camera, uint32_t side, int64_t time, const void *rgb, size_t bytes, char *err, size_t size) {
  return Try(err, size, [&] {
    if (!rgb) throw std::runtime_error("pixels are required");
    const auto collector = w->Collecting();
    std::vector<uint8_t> taken;
    w->backend->PublishSide(camera, side, time, rgb, bytes, collector ? &taken : nullptr);
    if (!taken.empty()) collector->Take(camera, time, std::move(taken), w->backend->Look(camera));
  }) ? 0 : -1;
}
size_t rs_axes(rs_world *w, rs_id model, rs_axis *out, size_t capacity) {
  std::vector<rs_axis> axes;
  char err[1];
  Try(err, sizeof err, [&] {
    if (w->backend->ByProgram().Watch(model)) w->backend->Step(0);
    axes = w->backend->ByProgram().Axes(model);
  });
  return Copy(axes, out, capacity);
}
int rs_push_axis(rs_world *w, rs_id joint, double effort, char *err, size_t size) {
  return Try(err, size, [&] { w->backend->ByProgram().Push(joint, effort); }) ? 0 : -1;
}
int rs_place_axis(rs_world *w, rs_id joint, double position, double velocity, char *err, size_t size) {
  return Try(err, size, [&] { w->backend->ByProgram().Place(joint, position, velocity); }) ? 0 : -1;
}
int rs_velocity(rs_world *w, rs_id model, double linear[3], double angular[3]) {
  bool found = false;
  Try(nullptr, 0, [&] {
    if (w->backend->ByProgram().Watch(model)) w->backend->Step(0);
    found = w->backend->ByProgram().Velocity(model, linear, angular);
  });
  return found ? 0 : -1;
}
int rs_set_velocity(rs_world *w, rs_id model, const double linear[3], const double angular[3], char *err, size_t size) {
  return Try(err, size, [&] { w->backend->ByProgram().Move(model, linear, angular); }) ? 0 : -1;
}
int rs_reset(rs_world *w, char *err, size_t size) {
  return Try(err, size, [&] {
    w->backend->Reset();
    *w->clock = w->backend->Latest()->sim_time_ns;
  }) ? 0 : -1;
}
int rs_collect(rs_world *w, const char *folder, double every, char *err, size_t size) {
  return Try(err, size, [&] {
    std::shared_ptr<robosim::Collector> last;
    if (folder && w->Collecting()) throw std::runtime_error("training data is being collected already");
    auto next = folder ? std::make_shared<robosim::Collector>(folder, every, w->backend->WorldName(), w->collect_trees) : nullptr;
    std::lock_guard lock(w->collector_mutex);
    last = std::move(w->collector), w->collector = std::move(next);
  }) ? 0 : -1;
}
void rs_collect_trees(rs_world *w, double metres) { w->collect_trees = metres > 0 ? metres : 0; }
uint64_t rs_collected(const rs_world *w) {
  const auto collector = w->Collecting();
  return collector ? collector->Count() : 0;
}
int rs_raycast(const rs_world *w, const double origin[3], const double direction[3], double max_distance,
               rs_hit *hit) {
  bool found = false;
  Try(nullptr, 0, [&] {
    const double length = std::hypot(direction[0], direction[1], direction[2]);
    if (!(length > 0)) return;
    const robosim::Vec3 o{origin[0], origin[1], origin[2]},
        d{direction[0] / length, direction[1] / length, direction[2] / length};
    const auto now = w->backend->Latest();
    std::lock_guard lock(w->rays_mutex);
    w->ReadyRays(*now);
    rs_hit h{};
    h.distance = w->rays->Cast(o, d, 0, max_distance, &h.visual);
    if (!std::isfinite(h.distance)) return;
    for (int k = 0; k < 3; ++k) h.point[k] = o[k] + h.distance * d[k];
    // Up to the model that stands directly in the world.
    for (rs_id id = h.visual; id;) {
      const auto &all = now->scene->entities;
      const auto at = std::find_if(all.begin(), all.end(), [&](const rs_entity &e) { return e.id == id; });
      if (at == all.end()) break;
      if (at->kind == RS_MODEL) h.model = id;
      id = at->parent;
    }
    if (hit) *hit = h;
    found = true;
  });
  return found;
}
int rs_top(const rs_world *w, double x, double y, double step, uint32_t columns, uint32_t rows, float *out) {
  return Try(nullptr, 0, [&] {
    constexpr double kSky = 20000;
    std::unordered_map<rs_id, bool> waters;  // of what was hit so far
    for (uint32_t r = 0; r < rows; ++r) {
      const auto now = w->backend->Latest();
      std::lock_guard lock(w->rays_mutex);
      w->ReadyRays(*now);
      for (uint32_t c = 0; c < columns; ++c) {
        rs_id hit = 0;
        double d = w->rays->Cast({x + c * step, y + r * step, kSky}, {0, 0, -1}, 0, 2 * kSky, &hit, false);
        for (int below = 0; below < 4 && std::isfinite(d); ++below) {
          const auto [known, fresh] = waters.try_emplace(hit, false);
          if (fresh) {
            const auto &all = w->rays_scene->visuals;
            const auto it = std::find_if(all.begin(), all.end(), [&](const rs_visual &v) { return v.id == hit; });
            rs_water water;
            known->second = it != all.end() && it->shape == RS_SHAPE_MESH && rs_mesh_water(it->mesh, &water);
          }
          if (!known->second) break;
          d = w->rays->Cast({x + c * step, y + r * step, kSky}, {0, 0, -1}, d + 0.001, 2 * kSky, &hit, false);
        }
        *out++ = std::isfinite(d) ? static_cast<float>(kSky - d) : -1e30f;
      }
    }
  }) ? 0 : -1;
}
const rs_marker_set *rs_markers(const rs_world *w, uint64_t seen) {
  const rs_marker_set *out = nullptr;
  Try(nullptr, 0, [&] {
    if (auto set = w->backend->Markers(seen)) out = &set.release()->view;
  });
  return out;
}
void rs_markers_free(const rs_marker_set *set) { delete reinterpret_cast<const robosim::MarkerSet *>(set); }
const rs_particle_set *rs_particles(const rs_world *w, uint64_t seen) {
  const rs_particle_set *out = nullptr;
  Try(nullptr, 0, [&] {
    if (auto set = w->backend->Particles(seen)) out = &set.release()->view;
  });
  return out;
}
void rs_particles_free(const rs_particle_set *set) { delete reinterpret_cast<const robosim::ParticleSet *>(set); }
size_t rs_joints(rs_world *w, rs_id model, rs_joint *out, size_t capacity) {
  size_t count = 0;
  Try(nullptr, 0, [&] {
    const auto all = w->backend->ByHand().Joints(model);
    std::copy_n(all.begin(), std::min(capacity, all.size()), out);
    count = all.size();
  });
  return count;
}
int rs_move_joint(rs_world *w, rs_id joint, int32_t how, double value, char *err, size_t size) {
  return Try(err, size, [&] { w->backend->ByHand().MoveJoint(joint, static_cast<rs_joint_move>(how), value); }) ? 0 : -1;
}
int32_t rs_drives(const rs_world *w, rs_id model) {
  int32_t kind = RS_DRIVE_NONE;
  Try(nullptr, 0, [&] { kind = w->backend->ByHand().DriveKind(model); });
  return kind;
}
int rs_drive(rs_world *w, rs_id model, const double linear[3], const double angular[3], char *err, size_t size) {
  return Try(err, size, [&] { w->backend->ByHand().Drive(model, linear, angular); }) ? 0 : -1;
}
int rs_pull(rs_world *w, rs_id entity, const double point[3], const double target[3]) {
  return Try(nullptr, 0, [&] { w->backend->ByHand().Pull(entity, point, target); }) ? 0 : -1;
}
void rs_let_go(rs_world *w) { robosim::PrepareThread(); w->backend->ByHand().LetGo(); }
void rs_watch_contacts(rs_world *w, int on) { w->backend->Inside().WatchContacts(on != 0); }
size_t rs_contacts(const rs_world *w, rs_contact *out, size_t capacity) {
  size_t count = 0;
  Try(nullptr, 0, [&] { count = Copy(w->backend->Inside().Contacts(), out, capacity); });
  return count;
}
size_t rs_frames(rs_world *w, rs_id model, rs_frame *out, size_t capacity) {
  size_t count = 0;
  Try(nullptr, 0, [&] { count = Copy(w->backend->Inside().Frames(model), out, capacity); });
  return count;
}
const rs_heightmap *rs_heightmap_load(const rs_world *w, rs_id visual, char *err, size_t size) {
  const rs_heightmap *out = nullptr;
  Try(err, size, [&] {
    const auto scene = w->backend->Latest()->scene;
    const auto at = std::find_if(scene->visuals.begin(), scene->visuals.end(), [&](const rs_visual &v) { return v.id == visual; });
    if (at == scene->visuals.end() || at->shape != RS_SHAPE_HEIGHTMAP) throw std::runtime_error("no heightmap with this id");
    auto owned = std::make_unique<OwnedHeightmap>();
    owned->heights = robosim::ReadHeights(*at);
    if (const auto g = scene->grounds.find(visual); g != scene->grounds.end()) {
      owned->layers = g->second.layers;
      std::snprintf(owned->view.photo, sizeof owned->view.photo, "%s", g->second.photo.c_str());
      std::snprintf(owned->view.fields, sizeof owned->view.fields, "%s", g->second.fields.c_str());
      std::copy_n(g->second.field_place, 3, owned->view.field_place);
    }
    rs_heightmap &v = owned->view;
    v.columns = owned->heights->columns, v.rows = owned->heights->rows;
    v.heights = owned->heights->values.data();
    v.size[0] = owned->heights->size[0], v.size[1] = owned->heights->size[1];
    std::copy_n(at->offset, 3, v.offset);
    v.layer_count = owned->layers.size(), v.layers = owned->layers.data();
    out = &owned.release()->view;
  });
  return out;
}
void rs_heightmap_free(const rs_heightmap *h) { delete reinterpret_cast<const OwnedHeightmap *>(h); }
void rs_get_environment(const rs_world *w, rs_environment *out) {
  *out = w->backend->Latest()->environment;
}
size_t rs_poses(const rs_world *w, rs_entity_pose *out, size_t capacity, int64_t *time) {
  const auto s = w->backend->Latest();
  if (time) *time = s->sim_time_ns;
  if (const auto collector = out ? w->Collecting() : nullptr) collector->Saw(s);
  return Copy(s->poses, out, capacity);
}

size_t rs_poses_at(const rs_world *w, int64_t moment, rs_entity_pose *out, size_t capacity, int64_t *time) {
  const auto latest = w->backend->Latest();
  if (!out) return latest->poses.size();
  const auto s = w->steps.At(moment, latest);
  if (time) *time = s->sim_time_ns;
  if (const auto collector = w->Collecting()) collector->Saw(s);
  return Copy(s->poses, out, capacity);
}
int64_t rs_next_moment(rs_world *w, double passed) {
  return w->window.Next(passed, w->backend->Latest()->sim_time_ns, w->backend->StepSizeNs());
}

size_t rs_topics(const rs_world *, rs_topic *out, size_t capacity) {
  std::vector<rs_topic> topics;
  char err[1];
  Try(err, sizeof err, [&] { topics = robosim::Topics(); });
  return Copy(topics, out, capacity);
}
rs_view *rs_view_open(const rs_world *w, const char *topic, char *err, size_t size) {
  rs_view *view = nullptr;
  Try(err, size, [&] {
    if (!topic) throw std::runtime_error("topic is required");
    view = new rs_view{robosim::View(topic, w->clock)};
  });
  return view;
}
const rs_view_data *rs_view_read(rs_view *view) { robosim::PrepareThread(); return &view->view.Read(); }
void rs_view_keep(rs_view *view, const char *number, int keep) {
  Try(nullptr, 0, [&] { view->view.Keep(number, keep != 0); });
}
size_t rs_view_samples(rs_view *view, const char *number, rs_sample *out, size_t capacity) {
  size_t count = 0;
  Try(nullptr, 0, [&] { count = view->view.Samples(number, out, capacity); });
  return count;
}
void rs_view_close(rs_view *view) {
  robosim::PrepareThread();
  delete view;
}
}

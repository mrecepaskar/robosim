// What a simulation engine must provide. gz-sim is the first implementation;
// our own engine replaces it behind this interface, one part at a time.
#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "climate.hpp"
#include "clouds.hpp"
#include "control.hpp"
#include "hands.hpp"
#include "insight.hpp"
#include "markers.hpp"
#include "particles.hpp"
#include "rays.hpp"
#include "robosim/core.h"

namespace robosim {

// What changes only when entities come or go; shared by all steps in between.
using Ground = GroundLook;

struct CameraLook;
struct Marks;

struct Scene {
  std::vector<rs_entity> entities;
  std::vector<rs_visual> visuals;
  std::vector<rs_light> lights;
  std::vector<rs_camera> cameras;
  std::map<rs_id, Ground> grounds;  // of the heightmaps
  std::shared_ptr<const Marks> marks;  // labels and the like
};

struct Snapshot {
  std::shared_ptr<const Scene> scene = std::make_shared<Scene>();
  int64_t sim_time_ns = 0;
  uint64_t scene_version = 0;
  double requested_rtf = 1.0;
  Showers showers;
  std::shared_ptr<const Lying> lying;  // none: alike everywhere
  rs_environment environment{};
  ClimateNow climate;
  rs_weather asked{};  // as the user set it; what falls depends on the temperature
  std::vector<rs_entity_pose> poses;
};

class Backend {
 public:
  virtual ~Backend() = default;
  virtual void Step(uint32_t steps) = 0;
  virtual void SetPaused(bool paused) = 0;
  virtual bool Paused() const = 0;
  // Edits throw std::runtime_error with a message meant for the user.
  virtual rs_id Spawn(const std::string &source, const std::string &name,
                      const rs_pose &pose, std::string *note) = 0;
  virtual void Remove(rs_id model) = 0;
  virtual void SetPose(rs_id model, const rs_pose &pose) = 0;
  virtual std::string ModelSdf(rs_id model) = 0;
  virtual void SetSun(const double direction[3]) = 0;
  virtual void SetWeather(const rs_weather &weather) = 0;
  virtual void SetWind(const rs_wind &wind) = 0;
  // These four may be called from any thread.
  virtual rs_wind Wind() const = 0;
  virtual void Gust(double speed, double duration) = 0;
  virtual void WindAt(const double place[3], double out[3]) const = 0;
  virtual void WindGraph(size_t points, float *speed, float *direction, double *span, double *now) const = 0;
  virtual int ShowerMap(uint8_t *out) const = 0;
  virtual uint32_t Strips(rs_strip *out, uint32_t most, uint64_t *version) const = 0;
  virtual int GroundMap(uint8_t *out) const = 0;
  virtual void AirAt(const double place[3], rs_air *out) const = 0;
  // Settings as words ("speed=6 gust=4"); answers with what counts then. From any thread; throws std::runtime_error.
  virtual void Listen(const rs_pose &head, float *stereo, size_t frames) = 0;
  virtual std::string Tell(const std::string &what, const std::string &text) = 0;
  virtual void Save(const std::string &path) = 0;
  // These two may be called from any thread.
  virtual bool GetCamera(rs_id camera, rs_camera &out) const = 0;
  virtual bool CameraWanted(rs_id camera) const = 0;
  // `taken`, when not null, gets the finished colour picture, lens and noise included.
  virtual void PublishImage(rs_id camera, rs_image_format format, int64_t sim_time_ns,
                            const void *pixels, size_t size, std::vector<uint8_t> *taken) = 0;
  virtual void PublishSide(rs_id camera, uint32_t side, int64_t sim_time_ns, const void *rgb, size_t size, std::vector<uint8_t> *taken) = 0;
  // Null when there is no such camera.
  virtual std::shared_ptr<const CameraLook> Look(rs_id camera) const = 0;
  // The snapshot is immutable; a new one is published after every step.
  virtual std::shared_ptr<const Snapshot> Latest() const = 0;
  // Null when nothing changed since that version.
  virtual std::unique_ptr<MarkerSet> Markers(uint64_t seen) const = 0;
  virtual std::unique_ptr<ParticleSet> Particles(uint64_t seen) const = 0;
  virtual Hands &ByHand() = 0;
  virtual Control &ByProgram() = 0;
  virtual void Reset() = 0;
  virtual Insight &Inside() = 0;
  virtual const std::string &WorldName() const = 0;
  virtual int64_t StepSizeNs() const = 0;
};

// Throws std::runtime_error when the world cannot be loaded.
std::unique_ptr<Backend> MakeGzBackend(const std::string &world_file,
                                       const std::string &server_config, const std::string &record_folder);

}  // namespace robosim

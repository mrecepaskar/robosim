// Sensors that cast rays through the scene on a worker thread and publish: LiDARs, and the cameras
// that see labels, boxes or heat. They need neither a graphics card nor a host that draws.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <sdf/Sensor.hh>

#include "clouds.hpp"
#include "parallel.hpp"
#include "particles.hpp"
#include "rays.hpp"
#include "robosim/core.h"
#include "video.hpp"
#include "words.hpp"

namespace robosim {

struct RaySensorSpec {
  rs_id id;
  sdf::Sensor sensor;
  std::string scope;    // default topic prefix
  std::string tf_name;  // default frame
  double resolution = 0;  // of a thermal camera, kelvin per step; 0: usual
  VideoHub *video = nullptr;
};

// What such sensors know about a visual, beyond its shape.
struct Mark {
  rs_id owner = 0;         // the entity that was given the label
  uint32_t instance = 0;   // which one with this label, from 1
  uint8_t label = 0;       // 0: none
  double temperature = 0;  // kelvin, 0: that of the air
  double retro = 0;        // how strongly it sends a laser back
  bool person = false;
  // Its temperature as a picture: black is `coldest`, white `hottest`.
  std::string heat;
  double coldest = 0, hottest = 0;
};
struct Marks {
  std::vector<rs_visual> visuals;
  std::vector<Mark> marks;     // one per visual
  double temperature = 288.15;  // of the air
  std::vector<rs_light> lights;
  std::map<rs_id, GroundLook> grounds;
  std::unordered_map<rs_id, uint32_t> index;  // from a visual to its place above
  const Mark &Of(rs_id visual) const {
    static const Mark none;
    const auto at = index.find(visual);
    return at == index.end() ? none : marks[at->second];
  }
};

// Metres per second in the world frame.
using Motions = std::unordered_map<rs_id, std::array<double, 3>>;

// What the weather takes from laser light, per metre.
struct Air {
  double radar = 0;           // decibels that rain takes from the waves of a radar, per metre
  double extinction = 0;      // all together
  double rain = 0, snow = 0;  // the parts that drops and flakes take
  double kelvin = 0, lapse = 0;  // at z = 0 and less for each metre up; 0 K: nobody has set it
  // For the cameras that see heat and infrared light.
  double sun[3] = {0, 0, 0};     // along which way it shines; 0 0 0: there is none
  double clouds = 0, wet = 0, cover = 0, humidity = 0.5, wind = 0;
  double rate = 0;               // rain, millimetres an hour
  Showers showers;               // where it falls; the numbers above are for the middle of a shower
  std::shared_ptr<const Lying> lying;  // where the ground is how wet and how white; none: as above everywhere
  /// The same at a place, without showers.
  Air Here(const double place[3]) const;
  std::shared_ptr<const std::unordered_map<rs_id, float>> warm;  // kelvin that things at work are above what sun and air make of them
};

struct RayView {
  const RayScene &scene;
  const Marks &marks;
  const std::vector<rs_entity_pose> &poses;
  int64_t time;
  const Motions &motions;  // of the sensors that need them
  Air air;
  const Smoke *smoke = nullptr;
  // Everything `before_ns` earlier, for sensors that need the motion of all; else empty.
  const std::vector<rs_entity_pose> *before = nullptr;
  int64_t before_ns = 0;

  // The distance, or infinity when fog takes too much of the echo. In clear air a surface is
  // seen up to `reach`; its echo falls with exp(-2 * extinction * r) / r^2.
  double Echo(double range, double reach) const {
    return air.extinction > 0 && range * std::exp(air.extinction * range) > reach ? INFINITY : range;
  }

  // The distance of a drop or flake that sends the ray back before `range`, or infinity. `seed`
  // is another one for each ray. What drops take from the light is what hits one of them, so this
  // happens after a metre with the probability 1 - exp(-extinction). Only a near one is seen: it
  // fills a part of the beam that falls with 1 / r^2, so its echo falls with 1 / r^4. With a
  // beam of 3 mrad, flakes of 3 mm and drops of 1.5 mm that ends at the distances below.
  double Drop(const Vec3 &from, const Vec3 &way, double range, double reach, uint64_t seed) const;
};

class RaySensor {
 public:
  explicit RaySensor(const RaySensorSpec &spec);
  virtual ~RaySensor() = default;
  virtual bool Wanted() const = 0;
  virtual bool NeedsMotion() const { return false; }  // its own
  virtual bool NeedsAllMotion() const { return false; }
  /// For a camera that has settings: MODEL/SENSOR, and what it does with "zoom=2".
  virtual std::string Name() const { return ""; }
  virtual std::string Tell(const std::vector<Word> &) { return ""; }
  virtual void Scan(const RayView &view, const rs_pose &pose) = 0;
  const rs_id id;
  double period_ns = 1;
  int64_t last = -1;

 protected:
  std::string frame;
};

// The kinds; each throws when its settings make no sense.
std::shared_ptr<RaySensor> MakeLidar(const RaySensorSpec &spec);
std::shared_ptr<RaySensor> MakeLabelCamera(const RaySensorSpec &spec);
std::shared_ptr<RaySensor> MakeThermalCamera(const RaySensorSpec &spec);
std::shared_ptr<RaySensor> MakeInfraredCamera(const RaySensorSpec &spec);
/// Whether a thermal camera asks for more than what Gazebo's does.
bool IsInfrared(const sdf::Sensor &sensor);
std::shared_ptr<RaySensor> MakeFlowSensor(const RaySensorSpec &spec);
std::shared_ptr<RaySensor> MakeDvl(const RaySensorSpec &spec);
std::shared_ptr<RaySensor> MakeRadar(const RaySensorSpec &spec);
std::shared_ptr<RaySensor> MakeEventCamera(const RaySensorSpec &spec);
std::shared_ptr<RaySensor> MakeMotionCamera(const RaySensorSpec &spec);
std::shared_ptr<RaySensor> MakeSonar(const RaySensorSpec &spec);
std::shared_ptr<RaySensor> MakeImagingSonar(const RaySensorSpec &spec);
// The kind of a custom sensor that casts rays, or nullptr.
using MakeCustom = std::shared_ptr<RaySensor> (*)(const RaySensorSpec &spec);
MakeCustom CustomKind(const sdf::Sensor &sensor);
// Whether it has the type "custom" and this one in gz:type, such as "optical_flow" or "dvl".
bool IsCustom(const sdf::Sensor &sensor, const char *type);

class RaySensorSystem {
 public:
  RaySensorSystem();
  ~RaySensorSystem();
  // The scene changed. Known sensors keep their publishers.
  void SetScene(const std::vector<RaySensorSpec> &sensors, std::shared_ptr<const Marks> marks);
  // Call after every step. Starts the scans that are due and wanted; waits only
  // when the previous ones are not done, so no scan is ever left out.
  /// The cameras among them that have settings.
  std::vector<std::shared_ptr<RaySensor>> Cameras() const;
  void Update(int64_t sim_time_ns, const std::vector<rs_entity_pose> &poses, const Air &air,
              const std::function<std::shared_ptr<const Smoke>()> &smoke);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace robosim

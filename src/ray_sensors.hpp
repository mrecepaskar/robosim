// Sensors that cast rays through the scene on a worker thread and publish: LiDARs, and the cameras
// that see labels, boxes or heat. They need neither a graphics card nor a host that draws.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <sdf/Sensor.hh>

#include "particles.hpp"
#include "rays.hpp"
#include "robosim/core.h"

namespace robosim {

struct RaySensorSpec {
  rs_id id;
  sdf::Sensor sensor;
  std::string scope;    // default topic prefix
  std::string tf_name;  // default frame
  double resolution = 0;  // of a thermal camera, kelvin per step; 0: usual
};

// What such sensors know about a visual, beyond its shape.
struct Mark {
  rs_id owner = 0;         // the entity that was given the label
  uint32_t instance = 0;   // which one with this label, from 1
  uint8_t label = 0;       // 0: none
  double temperature = 0;  // kelvin, 0: that of the air
  double retro = 0;        // how strongly it sends a laser back
};
struct Marks {
  std::vector<rs_visual> visuals;
  std::vector<Mark> marks;     // one per visual
  double temperature = 288.15;  // of the air
  std::unordered_map<rs_id, uint32_t> index;  // from a visual to its place above
  const Mark &Of(rs_id visual) const {
    static const Mark none;
    const auto at = index.find(visual);
    return at == index.end() ? none : marks[at->second];
  }
};

// Metres per second in the world frame.
using Motions = std::unordered_map<rs_id, std::array<double, 3>>;

struct RayView {
  const RayScene &scene;
  const Marks &marks;
  const std::vector<rs_entity_pose> &poses;
  int64_t time;
  const Motions &motions;  // of the sensors that need them
  double extinction = 0;   // of laser light in fog and rain, per metre
  const Smoke *smoke = nullptr;

  // The distance, or infinity when fog takes too much of the echo. In clear air a surface is
  // seen up to `reach`; its echo falls with exp(-2 * extinction * r) / r^2.
  double Echo(double range, double reach) const {
    return extinction > 0 && range * std::exp(extinction * range) > reach ? INFINITY : range;
  }
};

class RaySensor {
 public:
  explicit RaySensor(const RaySensorSpec &spec);
  virtual ~RaySensor() = default;
  virtual bool Wanted() const = 0;
  virtual bool NeedsMotion() const { return false; }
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
std::shared_ptr<RaySensor> MakeFlowSensor(const RaySensorSpec &spec);
std::shared_ptr<RaySensor> MakeDvl(const RaySensorSpec &spec);
// Whether it has the type "custom" and this one in gz:type, such as "optical_flow" or "dvl".
bool IsCustom(const sdf::Sensor &sensor, const char *type);

// Splits `count` pieces of work over a few threads when there are many.
void InParts(size_t count, const std::function<void(size_t from, size_t to)> &work);

class RaySensorSystem {
 public:
  RaySensorSystem();
  ~RaySensorSystem();
  // The scene changed. Known sensors keep their publishers.
  void SetScene(const std::vector<RaySensorSpec> &sensors, std::shared_ptr<const Marks> marks);
  // Call after every step. Starts the scans that are due and wanted; waits only
  // when the previous ones are not done, so no scan is ever left out.
  void Update(int64_t sim_time_ns, const std::vector<rs_entity_pose> &poses, double extinction,
              const std::function<std::shared_ptr<const Smoke>()> &smoke);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace robosim

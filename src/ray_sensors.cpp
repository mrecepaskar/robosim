#include "ray_sensors.hpp"

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <exception>
#include <mutex>
#include <thread>
#include <utility>

#include "messages.hpp"

namespace robosim {

RaySensor::RaySensor(const RaySensorSpec &spec) : id(spec.id), frame(SensorFrame(spec.sensor, spec.tf_name)) {
  if (spec.sensor.UpdateRate() > 0) period_ns = 1e9 / spec.sensor.UpdateRate();
}

Air Air::Here(const double place[3]) const {
  Air a = *this;
  if (!showers.map) return a;
  // The powers of AirOf in gz_backend.cpp.
  const double share = showers.Share(place), clear = extinction - rain - snow;
  a.showers = {};
  a.rain *= std::pow(share, 0.67), a.snow *= std::pow(share, 1.38), a.radar *= std::pow(share, 0.72), a.rate *= share;
  a.extinction = clear + a.rain + a.snow;
  return a;
}

double RayView::Drop(const Vec3 &from, const Vec3 &way, double range, double reach, uint64_t seed) const {
  double nearest = INFINITY;
  for (const auto &[takes, seen] : {std::pair{air.rain, 0.5}, {air.snow, 1.4}}) {
    if (takes <= 0) continue;
    // splitmix64: well mixed, and the same in every run.
    uint64_t x = seed += 0x9e3779b97f4a7c15u;
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9u, x = (x ^ (x >> 27)) * 0x94d049bb133111ebu, x ^= x >> 31;
    const double r = -std::log1p(-static_cast<double>(x >> 11) * 0x1p-53) / takes;
    if (r < std::min({range, nearest, seen * std::sqrt(reach)})) nearest = r;
  }
  if (!std::isfinite(nearest)) return nearest;
  // None falls below a roof.
  const Vec3 at{from[0] + nearest * way[0], from[1] + nearest * way[1], from[2] + nearest * way[2]};
  return std::isfinite(scene.Cast(at, {0, 0, 1}, 0, 1000, nullptr, false)) ? INFINITY : nearest;
}

MakeCustom CustomKind(const sdf::Sensor &sensor) {
  constexpr std::pair<const char *, MakeCustom> kKinds[] = {{"optical_flow", MakeFlowSensor}, {"dvl", MakeDvl}, {"radar", MakeRadar}, {"event_camera", MakeEventCamera},
                                                           {"motion_camera", MakeMotionCamera}, {"sonar", MakeSonar}, {"imaging_sonar", MakeImagingSonar}};
  for (const auto &[type, make] : kKinds)
    if (IsCustom(sensor, type)) return make;
  return nullptr;
}

namespace {
std::shared_ptr<RaySensor> Make(const RaySensorSpec &spec) {
  switch (spec.sensor.Type()) {
    case sdf::SensorType::SEGMENTATION_CAMERA:
    case sdf::SensorType::BOUNDINGBOX_CAMERA: return MakeLabelCamera(spec);
    case sdf::SensorType::THERMAL_CAMERA: return IsInfrared(spec.sensor) ? MakeInfraredCamera(spec) : MakeThermalCamera(spec);
    case sdf::SensorType::CUSTOM: return CustomKind(spec.sensor)(spec);
    default: return MakeLidar(spec);
  }
}
}  // namespace

struct RaySensorSystem::Impl {
  std::vector<std::shared_ptr<RaySensor>> sensors;
  std::shared_ptr<const Marks> marks;

  struct Job {
    int64_t time = 0;
    std::vector<std::shared_ptr<RaySensor>> due;
    std::vector<rs_entity_pose> poses;
    std::shared_ptr<const Marks> marks;
    Motions motions;
    Air air;
    std::shared_ptr<const Smoke> smoke;
    std::vector<rs_entity_pose> before;
    int64_t before_ns = 0;
  };
  // All places one step ago, kept only when a scan that needs them comes next.
  std::vector<rs_entity_pose> before;
  int64_t before_time = 0, step = 0, last_time = 0;
  // Where the sensors that need their motion were one step ago.
  std::unordered_map<rs_id, std::array<double, 3>> places;
  int64_t places_time = 0;
  std::mutex mutex;
  std::condition_variable changed;
  std::unique_ptr<Job> job;  // guarded by mutex; stays until it is done
  bool stop = false;
  std::thread worker;

  void Run() {
    std::shared_ptr<const Marks> built;
    std::unique_ptr<RayScene> scene;
    std::unique_lock lock(mutex);
    for (;;) {
      changed.wait(lock, [&] { return stop || job; });
      if (stop) return;
      Job &now = *job;
      lock.unlock();
      try {
        if (built != now.marks) scene = std::make_unique<RayScene>(now.marks->visuals), built = now.marks;
        scene->Move(now.poses);
        RayView view{*scene, *now.marks, now.poses, now.time, now.motions, now.air, now.smoke.get(), &now.before, now.before_ns};
        for (const auto &sensor : now.due)
          for (const auto &p : now.poses)
            if (p.id == sensor->id) {
              view.air = now.air.Here(p.pose.p);
              sensor->Scan(view, p.pose);
            }
      } catch (const std::exception &e) {
        std::fprintf(stderr, "[robosim] a scan failed: %s\n", e.what());
      }
      lock.lock();
      job.reset();
      changed.notify_all();
    }
  }
};

RaySensorSystem::RaySensorSystem() : impl_(std::make_unique<Impl>()) {}

RaySensorSystem::~RaySensorSystem() {
  {
    std::lock_guard lock(impl_->mutex);
    impl_->stop = true;
  }
  impl_->changed.notify_all();
  if (impl_->worker.joinable()) impl_->worker.join();
}

void RaySensorSystem::SetScene(const std::vector<RaySensorSpec> &specs, std::shared_ptr<const Marks> marks) {
  std::vector<std::shared_ptr<RaySensor>> next;
  for (const auto &spec : specs) {
    const auto known = std::find_if(impl_->sensors.begin(), impl_->sensors.end(), [&](const auto &l) { return l->id == spec.id; });
    next.push_back(known != impl_->sensors.end() ? *known : Make(spec));
  }
  impl_->sensors = std::move(next);
  impl_->marks = std::move(marks);
}

std::vector<std::shared_ptr<RaySensor>> RaySensorSystem::Cameras() const {
  std::vector<std::shared_ptr<RaySensor>> all;
  for (const auto &s : impl_->sensors)
    if (!s->Name().empty()) all.push_back(s);
  return all;
}

void RaySensorSystem::Update(int64_t time, const std::vector<rs_entity_pose> &poses, const Air &air,
                             const std::function<std::shared_ptr<const Smoke>()> &smoke) {
  Motions motions;
  std::unordered_map<rs_id, std::array<double, 3>> places;
  const double passed = (time - impl_->places_time) * 1e-9;
  for (const auto &l : impl_->sensors) {
    if (!l->NeedsMotion()) continue;
    for (const auto &p : poses) {
      if (p.id != l->id) continue;
      places[l->id] = {p.pose.p[0], p.pose.p[1], p.pose.p[2]};
      auto &speed = motions[l->id] = {0, 0, 0};
      if (const auto old = impl_->places.find(l->id); old != impl_->places.end() && passed > 0 && passed < 0.1)
        for (int k = 0; k < 3; ++k) speed[k] = (p.pose.p[k] - old->second[k]) / passed;
      break;
    }
  }
  impl_->places = std::move(places), impl_->places_time = time;
  impl_->step = time - impl_->last_time, impl_->last_time = time;
  std::vector<rs_entity_pose> before;
  const int64_t before_ns = time - impl_->before_time;
  if (before_ns > 0 && before_ns < 100'000'000) before = std::move(impl_->before);
  impl_->before.clear();
  std::vector<std::shared_ptr<RaySensor>> due;
  for (const auto &l : impl_->sensors) {
    const bool rewound = time < l->last;
    if (!rewound && l->last >= 0 && std::floor(time / l->period_ns) <= std::floor(l->last / l->period_ns)) continue;
    if (!l->Wanted()) continue;
    l->last = time;
    due.push_back(l);
  }
  for (const auto &l : impl_->sensors)
    if (l->NeedsAllMotion() && l->Wanted() && std::floor((time + 1.5 * impl_->step) / l->period_ns) > std::floor(l->last / l->period_ns)) {
      impl_->before = poses, impl_->before_time = time;
      break;
    }
  if (due.empty()) return;
  auto job = std::make_unique<Impl::Job>(Impl::Job{time, std::move(due), poses, impl_->marks, std::move(motions), air, smoke(), std::move(before), before_ns});
  std::unique_lock lock(impl_->mutex);
  if (!impl_->worker.joinable()) impl_->worker = std::thread([this] { impl_->Run(); });
  impl_->changed.wait(lock, [&] { return !impl_->job; });
  impl_->job = std::move(job);
  impl_->changed.notify_all();
}

}  // namespace robosim

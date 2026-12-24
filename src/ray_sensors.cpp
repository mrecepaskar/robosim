#include "ray_sensors.hpp"

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <exception>
#include <future>
#include <mutex>
#include <thread>

#include "messages.hpp"

namespace robosim {

RaySensor::RaySensor(const RaySensorSpec &spec) : id(spec.id), frame(SensorFrame(spec.sensor, spec.tf_name)) {
  if (spec.sensor.UpdateRate() > 0) period_ns = 1e9 / spec.sensor.UpdateRate();
}

void InParts(size_t count, const std::function<void(size_t, size_t)> &work) {
  const size_t parts = count > 10000 ? 4 : 1;
  std::vector<std::future<void>> others;
  for (size_t p = 1; p < parts; ++p) others.push_back(std::async(std::launch::async, work, count * p / parts, count * (p + 1) / parts));
  work(0, count / parts);
  for (auto &o : others) o.get();
}

namespace {
std::shared_ptr<RaySensor> Make(const RaySensorSpec &spec) {
  switch (spec.sensor.Type()) {
    case sdf::SensorType::SEGMENTATION_CAMERA:
    case sdf::SensorType::BOUNDINGBOX_CAMERA: return MakeLabelCamera(spec);
    case sdf::SensorType::THERMAL_CAMERA: return MakeThermalCamera(spec);
    case sdf::SensorType::CUSTOM: return IsCustom(spec.sensor, "dvl") ? MakeDvl(spec) : MakeFlowSensor(spec);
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
    double extinction = 0;
    std::shared_ptr<const Smoke> smoke;
  };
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
        const RayView view{*scene, *now.marks, now.poses, now.time, now.motions, now.extinction, now.smoke.get()};
        for (const auto &sensor : now.due)
          for (const auto &p : now.poses)
            if (p.id == sensor->id) sensor->Scan(view, p.pose);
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

void RaySensorSystem::Update(int64_t time, const std::vector<rs_entity_pose> &poses, double extinction,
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
  std::vector<std::shared_ptr<RaySensor>> due;
  for (const auto &l : impl_->sensors) {
    const bool rewound = time < l->last;
    if (!rewound && l->last >= 0 && std::floor(time / l->period_ns) <= std::floor(l->last / l->period_ns)) continue;
    if (!l->Wanted()) continue;
    l->last = time;
    due.push_back(l);
  }
  if (due.empty()) return;
  auto job = std::make_unique<Impl::Job>(Impl::Job{time, std::move(due), poses, impl_->marks, std::move(motions), extinction, smoke()});
  std::unique_lock lock(impl_->mutex);
  if (!impl_->worker.joinable()) impl_->worker = std::thread([this] { impl_->Run(); });
  impl_->changed.wait(lock, [&] { return !impl_->job; });
  impl_->job = std::move(job);
  impl_->changed.notify_all();
}

}  // namespace robosim

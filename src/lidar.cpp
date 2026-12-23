#include "lidar.hpp"

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <exception>
#include <future>
#include <limits>
#include <mutex>
#include <random>
#include <stdexcept>
#include <thread>
#include <unordered_map>

#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/pointcloud_packed.pb.h>
#include <gz/transport/TopicUtils.hh>
#include <sdf/Lidar.hh>
#include <sdf/Noise.hh>

#include "messages.hpp"
#include "rays.hpp"

namespace robosim {
namespace {

struct Lidar {
  rs_id id = 0;
  std::string frame;
  gz::transport::Node::Publisher scan, points;
  uint32_t columns = 1, rows = 1;
  double left = 0, right = 0, low = 0, high = 0;  // radians
  double range_min = 0, range_max = 0, period_ns = 1, stddev = 0, bias = 0;
  std::mt19937 random;
  int64_t last = -1;

  Lidar(gz::transport::Node &node, const LidarSpec &spec) : id(spec.id), random(static_cast<uint32_t>(spec.id)) {
    const sdf::Lidar &l = *spec.sensor.LidarSensor();
    const auto samples = [](unsigned n, double resolution) {
      return static_cast<uint32_t>(std::max(1.0, std::round(n * (resolution > 0 ? resolution : 1))));
    };
    columns = samples(l.HorizontalScanSamples(), l.HorizontalScanResolution());
    rows = samples(l.VerticalScanSamples(), l.VerticalScanResolution());
    left = l.HorizontalScanMinAngle().Radian(), right = l.HorizontalScanMaxAngle().Radian();
    low = l.VerticalScanMinAngle().Radian(), high = l.VerticalScanMaxAngle().Radian();
    range_min = l.RangeMin(), range_max = l.RangeMax();
    if (spec.sensor.UpdateRate() > 0) period_ns = 1e9 / spec.sensor.UpdateRate();
    const sdf::Noise &noise = l.LidarNoise();
    if (noise.Type() != sdf::NoiseType::NONE) {
      stddev = noise.StdDev();
      bias = noise.Mean();
      if (noise.BiasStdDev() > 0 || noise.BiasMean() != 0)
        bias += std::normal_distribution<double>(noise.BiasMean(), std::max(noise.BiasStdDev(), 1e-12))(random);
    }
    std::string topic = spec.sensor.Topic().empty() ? spec.scope + "/scan" : spec.sensor.Topic();
    topic = gz::transport::TopicUtils::AsValidTopic(topic);
    if (topic.empty()) throw std::runtime_error("not a valid LiDAR topic: " + spec.sensor.Topic());
    if (topic[0] != '/') topic = '/' + topic;
    scan = node.Advertise<gz::msgs::LaserScan>(topic);
    points = node.Advertise<gz::msgs::PointCloudPacked>(topic + "/points");
    frame = SensorFrame(spec.sensor, spec.tf_name);
  }

  double Step(double from, double to, uint32_t n) const { return n > 1 ? (to - from) / (n - 1) : 0; }

  void Scan(const RayScene &scene, const rs_pose &pose, int64_t time) {
    const Vec3 origin{pose.p[0], pose.p[1], pose.p[2]};
    const auto rotation = RotationOf(pose.q);
    const double turn = Step(left, right, columns), tilt = Step(low, high, rows);
    std::vector<Vec3> rays(size_t{columns} * rows);  // in the sensor's frame
    std::vector<double> ranges(rays.size());
    const auto cast = [&](size_t from, size_t to) {
      for (size_t i = from; i < to; ++i) {
        const double a = left + turn * static_cast<double>(i % columns), b = low + tilt * static_cast<double>(i / columns);
        rays[i] = {std::cos(b) * std::cos(a), std::cos(b) * std::sin(a), std::sin(b)};
        ranges[i] = scene.Cast(origin, Rotate(rotation, rays[i]), range_min, range_max);
      }
    };
    const size_t parts = rays.size() > 10000 ? 4 : 1;
    std::vector<std::future<void>> others;
    for (size_t p = 1; p < parts; ++p)
      others.push_back(std::async(std::launch::async, cast, rays.size() * p / parts, rays.size() * (p + 1) / parts));
    cast(0, rays.size() / parts);
    for (auto &o : others) o.get();
    if (stddev > 0 || bias != 0) {
      std::normal_distribution<double> noise(0, 1);
      for (double &r : ranges)
        if (std::isfinite(r)) r = std::clamp(r + bias + stddev * noise(random), range_min, range_max);
    }
    if (scan.HasConnections()) PublishScan(ranges, pose, time, turn, tilt);
    if (points.HasConnections()) PublishPoints(ranges, rays, time);
  }

  void PublishScan(const std::vector<double> &ranges, const rs_pose &pose, int64_t time, double turn, double tilt) {
    gz::msgs::LaserScan m;
    SetTime(m.mutable_header(), time);
    SetField(m.mutable_header(), "frame_id", frame);
    m.set_frame(frame);
    auto *p = m.mutable_world_pose()->mutable_position();
    p->set_x(pose.p[0]), p->set_y(pose.p[1]), p->set_z(pose.p[2]);
    auto *q = m.mutable_world_pose()->mutable_orientation();
    q->set_w(pose.q[0]), q->set_x(pose.q[1]), q->set_y(pose.q[2]), q->set_z(pose.q[3]);
    m.set_angle_min(left), m.set_angle_max(right), m.set_angle_step(turn), m.set_count(columns);
    m.set_vertical_angle_min(low), m.set_vertical_angle_max(high);
    m.set_vertical_angle_step(tilt), m.set_vertical_count(rows);
    m.set_range_min(range_min), m.set_range_max(range_max);
    m.mutable_ranges()->Reserve(static_cast<int>(ranges.size()));
    m.mutable_intensities()->Reserve(static_cast<int>(ranges.size()));
    for (double r : ranges) m.add_ranges(r), m.add_intensities(0);
    scan.Publish(m);
  }

  void PublishPoints(const std::vector<double> &ranges, const std::vector<Vec3> &rays, int64_t time) {
    using Field = gz::msgs::PointCloudPacked::Field;
    constexpr uint32_t kSize = 24;
    gz::msgs::PointCloudPacked m;
    SetTime(m.mutable_header(), time);
    SetField(m.mutable_header(), "frame_id", frame);
    const auto field = [&](const char *name, uint32_t offset, Field::DataType type) {
      auto *f = m.add_field();
      f->set_name(name), f->set_offset(offset), f->set_datatype(type), f->set_count(1);
    };
    field("x", 0, Field::FLOAT32), field("y", 4, Field::FLOAT32), field("z", 8, Field::FLOAT32);
    field("intensity", 16, Field::FLOAT32), field("ring", 20, Field::UINT16);
    m.set_width(columns), m.set_height(rows);
    m.set_point_step(kSize), m.set_row_step(kSize * columns);
    m.set_is_dense(false);
    std::string &data = *m.mutable_data();
    data.assign(ranges.size() * kSize, '\0');
    for (size_t i = 0; i < ranges.size(); ++i) {
      float xyz[3];
      for (int k = 0; k < 3; ++k)
        xyz[k] = std::isfinite(ranges[i]) ? static_cast<float>(ranges[i] * rays[i][k]) : std::numeric_limits<float>::infinity();
      const auto ring = static_cast<uint16_t>(i / columns);
      std::memcpy(&data[i * kSize], xyz, sizeof xyz);
      std::memcpy(&data[i * kSize + 20], &ring, sizeof ring);
    }
    points.Publish(m);
  }
};

}  // namespace

struct LidarSystem::Impl {
  explicit Impl(gz::transport::Node &n) : node(n) {}
  gz::transport::Node &node;
  std::vector<std::shared_ptr<Lidar>> lidars;
  std::shared_ptr<const std::vector<rs_visual>> visuals;

  struct Job {
    int64_t time = 0;
    std::vector<std::shared_ptr<Lidar>> due;
    std::vector<rs_entity_pose> poses;
    std::shared_ptr<const std::vector<rs_visual>> visuals;
  };
  std::mutex mutex;
  std::condition_variable changed;
  std::unique_ptr<Job> job;  // guarded by mutex; stays until it is done
  bool stop = false;
  std::thread worker;

  void Run() {
    std::shared_ptr<const std::vector<rs_visual>> built;
    std::unique_ptr<RayScene> scene;
    std::unique_lock lock(mutex);
    for (;;) {
      changed.wait(lock, [&] { return stop || job; });
      if (stop) return;
      Job &now = *job;
      lock.unlock();
      try {
        if (built != now.visuals) scene = std::make_unique<RayScene>(*now.visuals), built = now.visuals;
        scene->Move(now.poses);
        for (const auto &lidar : now.due)
          for (const auto &p : now.poses)
            if (p.id == lidar->id) lidar->Scan(*scene, p.pose, now.time);
      } catch (const std::exception &e) {
        std::fprintf(stderr, "[robosim] LiDAR scan failed: %s\n", e.what());
      }
      lock.lock();
      job.reset();
      changed.notify_all();
    }
  }
};

LidarSystem::LidarSystem(gz::transport::Node &node) : impl_(std::make_unique<Impl>(node)) {}

LidarSystem::~LidarSystem() {
  {
    std::lock_guard lock(impl_->mutex);
    impl_->stop = true;
  }
  impl_->changed.notify_all();
  if (impl_->worker.joinable()) impl_->worker.join();
}

void LidarSystem::SetScene(const std::vector<LidarSpec> &specs, std::shared_ptr<const std::vector<rs_visual>> visuals) {
  std::vector<std::shared_ptr<Lidar>> next;
  for (const auto &spec : specs) {
    const auto known = std::find_if(impl_->lidars.begin(), impl_->lidars.end(), [&](const auto &l) { return l->id == spec.id; });
    next.push_back(known != impl_->lidars.end() ? *known : std::make_shared<Lidar>(impl_->node, spec));
  }
  impl_->lidars = std::move(next);
  impl_->visuals = std::move(visuals);
}

void LidarSystem::Update(int64_t time, const std::vector<rs_entity_pose> &poses) {
  std::vector<std::shared_ptr<Lidar>> due;
  for (const auto &l : impl_->lidars) {
    const bool rewound = time < l->last;
    if (!rewound && l->last >= 0 && std::floor(time / l->period_ns) <= std::floor(l->last / l->period_ns)) continue;
    if (!l->scan.HasConnections() && !l->points.HasConnections()) continue;
    l->last = time;
    due.push_back(l);
  }
  if (due.empty()) return;
  auto job = std::make_unique<Impl::Job>(Impl::Job{time, std::move(due), poses, impl_->visuals});
  std::unique_lock lock(impl_->mutex);
  if (!impl_->worker.joinable()) impl_->worker = std::thread([this] { impl_->Run(); });
  impl_->changed.wait(lock, [&] { return !impl_->job; });
  impl_->job = std::move(job);
  impl_->changed.notify_all();
}

}  // namespace robosim

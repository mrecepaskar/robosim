// LiDARs: distances along a grid of angles.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <random>
#include <stdexcept>

#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/pointcloud_packed.pb.h>
#include <gz/msgs/convert/Pose.hh>
#include <gz/transport/Node.hh>
#include <gz/transport/TopicUtils.hh>
#include <sdf/Lidar.hh>
#include <sdf/Noise.hh>

#include "messages.hpp"
#include "ray_sensors.hpp"

namespace robosim {
namespace {

struct Lidar : RaySensor {
  gz::transport::Node node;  // one each: a node cannot advertise the same topic twice
  gz::math::Pose3d mount;  // on the link
  mutable gz::transport::Node::Publisher scan, points;
  uint32_t columns = 1, rows = 1;
  double left = 0, right = 0, low = 0, high = 0;  // radians
  double range_min = 0, range_max = 0, stddev = 0, bias = 0;
  std::mt19937 random;

  explicit Lidar(const RaySensorSpec &spec) : RaySensor(spec), random(static_cast<uint32_t>(spec.id)) {
    const sdf::Lidar &l = *spec.sensor.LidarSensor();
    const auto samples = [](unsigned n, double resolution) {
      return static_cast<uint32_t>(std::max(1.0, std::round(n * (resolution > 0 ? resolution : 1))));
    };
    columns = samples(l.HorizontalScanSamples(), l.HorizontalScanResolution());
    rows = samples(l.VerticalScanSamples(), l.VerticalScanResolution());
    left = l.HorizontalScanMinAngle().Radian(), right = l.HorizontalScanMaxAngle().Radian();
    low = l.VerticalScanMinAngle().Radian(), high = l.VerticalScanMaxAngle().Radian();
    range_min = l.RangeMin(), range_max = l.RangeMax();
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
    mount = spec.sensor.RawPose();
  }

  double Step(double from, double to, uint32_t n) const { return n > 1 ? (to - from) / (n - 1) : 0; }

  bool Wanted() const override { return scan.HasConnections() || points.HasConnections(); }

  void Scan(const RayView &view, const rs_pose &pose) override {
    const Vec3 origin{pose.p[0], pose.p[1], pose.p[2]};
    const auto rotation = RotationOf(pose.q);
    const double turn = Step(left, right, columns), tilt = Step(low, high, rows);
    std::vector<Vec3> rays(size_t{columns} * rows);  // in the sensor's frame
    std::vector<double> ranges(rays.size()), retro(rays.size());
    std::vector<rs_id> hits(rays.size());
    InParts(rays.size(), [&](size_t from, size_t to) {
      for (size_t i = from; i < to; ++i) {
        const double a = left + turn * static_cast<double>(i % columns), b = low + tilt * static_cast<double>(i / columns);
        rays[i] = {std::cos(b) * std::cos(a), std::cos(b) * std::sin(a), std::sin(b)};
        const Vec3 dir = Rotate(rotation, rays[i]);
        rs_id hit = 0;
        ranges[i] = view.scene.Cast(origin, dir, range_min, range_max, &hit);
        if (view.smoke) {
          const double back = view.smoke->Cast(origin, dir, range_min, std::min(ranges[i], range_max), static_cast<uint64_t>(view.time) ^ (i << 40) ^ id);
          if (back < std::min(ranges[i], range_max)) ranges[i] = back, hit = 0;
        }
        if (view.air.rain > 0 || view.air.snow > 0) {
          const double back = view.Drop(origin, dir, std::min(ranges[i], range_max), range_max, (static_cast<uint64_t>(view.time) * 0x2545f4914f6cdd1du) ^ (i << 32) ^ id);
          if (back >= range_min && std::isfinite(back)) ranges[i] = back, hit = 0;
        }
        ranges[i] = view.Echo(ranges[i], range_max);
        if (hit && std::isfinite(ranges[i])) retro[i] = view.marks.Of(hit).retro, hits[i] = hit;
      }
    });
    if (stddev > 0 || bias != 0) {
      std::normal_distribution<double> noise(0, 1);
      for (double &r : ranges)
        if (std::isfinite(r)) r = std::clamp(r + bias + stddev * noise(random), range_min, range_max);
    }
    if (scan.HasConnections()) PublishScan(ranges, retro, view.time, turn, tilt, pose);
    if (points.HasConnections()) PublishPoints(ranges, retro, rays, hits, view.marks, view.time);
  }

  void PublishScan(const std::vector<double> &ranges, const std::vector<double> &retro, int64_t time, double turn, double tilt,
                   const rs_pose &pose) {
    gz::msgs::LaserScan m;
    SetTime(m.mutable_header(), time);
    SetField(m.mutable_header(), "frame_id", frame);
    m.set_frame(frame);
    // As in Gazebo this is the pose on the link, in spite of the name. PX4 finds out from it
    // which way a distance sensor looks.
    gz::msgs::Set(m.mutable_world_pose(), mount);
    // Where it truly was, for those who draw the scan (views.cpp).
    char text[256];
    std::snprintf(text, sizeof text, "%.9g %.9g %.9g %.9g %.9g %.9g %.9g", pose.p[0], pose.p[1], pose.p[2], pose.q[0], pose.q[1], pose.q[2], pose.q[3]);
    SetField(m.mutable_header(), "robosim_pose", text);
    m.set_angle_min(left), m.set_angle_max(right), m.set_angle_step(turn), m.set_count(columns);
    m.set_vertical_angle_min(low), m.set_vertical_angle_max(high);
    m.set_vertical_angle_step(tilt), m.set_vertical_count(rows);
    m.set_range_min(range_min), m.set_range_max(range_max);
    m.mutable_ranges()->Reserve(static_cast<int>(ranges.size()));
    m.mutable_intensities()->Reserve(static_cast<int>(ranges.size()));
    for (size_t i = 0; i < ranges.size(); ++i) m.add_ranges(ranges[i]), m.add_intensities(retro[i]);
    scan.Publish(m);
  }

  void PublishPoints(const std::vector<double> &ranges, const std::vector<double> &retro, const std::vector<Vec3> &rays, const std::vector<rs_id> &hits, const Marks &marks, int64_t time) {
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
    // In a world with labels every point knows what it lies on, as the pixels of a segmentation camera do.
    const bool labels = std::any_of(marks.marks.begin(), marks.marks.end(), [](const Mark &m) { return m.label != 0; });
    if (labels) field("label", 22, Field::UINT8), field("instance", 12, Field::UINT32);
    m.set_width(columns), m.set_height(rows);
    m.set_point_step(kSize), m.set_row_step(kSize * columns);
    m.set_is_dense(false);
    std::string &data = *m.mutable_data();
    data.assign(ranges.size() * kSize, '\0');
    for (size_t i = 0; i < ranges.size(); ++i) {
      float xyz[3];
      for (int k = 0; k < 3; ++k)
        xyz[k] = std::isfinite(ranges[i]) ? static_cast<float>(ranges[i] * rays[i][k]) : std::numeric_limits<float>::infinity();
      const auto strength = static_cast<float>(retro[i]);
      std::memcpy(&data[i * kSize + 16], &strength, sizeof strength);
      const auto ring = static_cast<uint16_t>(i / columns);
      std::memcpy(&data[i * kSize], xyz, sizeof xyz);
      std::memcpy(&data[i * kSize + 20], &ring, sizeof ring);
      if (!labels || !hits[i]) continue;
      const Mark &mark = marks.Of(hits[i]);
      std::memcpy(&data[i * kSize + 12], &mark.instance, sizeof mark.instance);
      data[i * kSize + 22] = static_cast<char>(mark.label);
    }
    points.Publish(m);
  }
};

}  // namespace

std::shared_ptr<RaySensor> MakeLidar(const RaySensorSpec &spec) { return std::make_shared<Lidar>(spec); }

}  // namespace robosim

// Sound that comes back.
//
// "sonar" (type "custom", gz:type "sonar"): the ultrasonic rangefinder of small robots and drones. It listens in a cone and tells the nearest
// thing whose echo is strong enough. Smooth walls throw sound on like a mirror, so one that stands askew is not heard, and a thin pole only
// from near. The message is a LaserScan with one ray, which PX4 and ROS take for a distance sensor.
//
// "imaging_sonar": the forward-looking sonar of underwater vehicles. A picture with a column for each beam, left to right, and a row for each
// distance, the farthest above; what lies in between in height falls together. Things throw shadows, and the grain of the sound is in it.
#include <algorithm>
#include <cmath>
#include <cstring>
#include <mutex>
#include <random>
#include <stdexcept>
#include <vector>

#include <gz/msgs/image.pb.h>
#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/Utility.hh>
#include <gz/transport/Node.hh>
#include <gz/transport/TopicUtils.hh>

#include "camera.hpp"
#include "messages.hpp"
#include "ray_sensors.hpp"

namespace robosim {
namespace {

struct Settings {
  sdf::ElementPtr e;
  double operator()(const char *name, double usual, double least, double most) const {
    const double v = e ? e->Get<double>(name, usual).first : usual;
    if (!(v >= least && v <= most)) throw std::runtime_error(std::string("a sonar cannot have this ") + name);
    return v;
  }
};

Settings Of(const RaySensorSpec &spec, const char *name) {
  const auto e = spec.sensor.Element();
  return {e && e->HasElement(name) ? e->GetElement(name) : nullptr};
}

std::string TopicOf(const RaySensorSpec &spec, const char *usual) {
  const std::string topic = gz::transport::TopicUtils::AsValidTopic(spec.sensor.Topic().empty() ? spec.scope + usual : spec.sensor.Topic());
  if (topic.empty()) throw std::runtime_error("not a valid sensor topic: " + spec.sensor.Topic());
  return topic[0] == '/' ? topic : '/' + topic;
}

struct Sonar : RaySensor {
  double fov, least, most, step, noise;
  std::mt19937_64 random;
  gz::math::Pose3d mount;
  gz::transport::Node node;
  mutable gz::transport::Node::Publisher publisher;

  explicit Sonar(const RaySensorSpec &spec) : RaySensor(spec), random(spec.id), mount(spec.sensor.RawPose()) {
    const Settings s = Of(spec, "gz:sonar");
    fov = s("fov", 0.52, 0.01, 2.8), least = s("min_range", 0.2, 0, 1000), most = s("max_range", 5, 0.01, 10000);
    step = s("resolution", 0.01, 1e-4, 10), noise = s("noise", 0.005, 0, 100);
    if (least >= most) throw std::runtime_error("the ranges of the sonar make no sense");
    publisher = node.Advertise<gz::msgs::LaserScan>(TopicOf(spec, "/sonar"));
  }
  bool Wanted() const override { return publisher.HasConnections(); }

  void Scan(const RayView &view, const rs_pose &pose) override {
    const Vec3 origin{pose.p[0], pose.p[1], pose.p[2]};
    const auto rotation = RotationOf(pose.q);
    // Rings of rays, each for the same share of the cone.
    constexpr int kRays = 1500;
    struct Echo { double range, strength; };
    std::vector<Echo> echoes;
    const double cap = 1 - std::cos(fov / 2), share = 1.0 / kRays;
    for (int i = 0; i < kRays; ++i) {
      const double c = 1 - cap * (i + 0.5) / kRays, s = std::sqrt(1 - c * c), turn = i * 2.399963229728653;  // the golden angle
      double facing = 0;
      const double range = view.scene.Cast(origin, Rotate(rotation, {c, s * std::cos(turn), s * std::sin(turn)}), 1e-3, most, nullptr, true, &facing);
      if (!std::isfinite(range)) continue;
      // Mostly a mirror, about 8 degrees wide, and a little like chalk. The beam is weaker at its edge.
      const double tilt = std::acos(std::clamp(facing, 0.0, 1.0)) / 0.14, beam = 1 - 0.75 * (1 - c) / cap;
      echoes.push_back({range, share * beam * (std::exp(-tilt * tilt / 2) + 0.005 * facing)});
    }
    std::sort(echoes.begin(), echoes.end(), [](const Echo &a, const Echo &b) { return a.range < b.range; });
    // What comes within a few waves adds up. At the greatest distance a wall ahead is ten decibels louder than the least that is heard.
    const double full = 0.5 * std::min(1.0, 2 * 0.14 * 0.14 / cap);
    double found = INFINITY, sum = 0;
    for (size_t first = 0, i = 0; i < echoes.size() && !std::isfinite(found); ++i) {
      sum += echoes[i].strength;
      while (echoes[i].range - echoes[first].range > std::max(0.05, 0.02 * most)) sum -= echoes[first++].strength;
      const double loss = echoes[i].range / most;
      if (sum >= 0.1 * full * loss * loss) found = echoes[first].range;
    }
    if (std::isfinite(found)) {
      found = std::round((found + noise * std::normal_distribution<double>(0, 1)(random)) / step) * step;
      found = std::max(found, least);  // nearer things ring as at the least distance
    }
    gz::msgs::LaserScan m;
    SetTime(m.mutable_header(), view.time);
    SetField(m.mutable_header(), "frame_id", frame);
    m.set_frame(frame);
    gz::msgs::Set(m.mutable_world_pose(), mount);
    m.set_count(1), m.set_vertical_count(1), m.set_range_min(least), m.set_range_max(most);
    m.add_ranges(found), m.add_intensities(0);
    publisher.Publish(m);
  }
};

struct ImagingSonar : RaySensor {
  double wide, high, least, most, grain, floor;
  uint32_t beams, bins;
  std::mt19937_64 random;
  std::shared_ptr<VideoTap> video;
  gz::transport::Node node;
  mutable gz::transport::Node::Publisher publisher;

  explicit ImagingSonar(const RaySensorSpec &spec) : RaySensor(spec), random(spec.id) {
    const Settings s = Of(spec, "gz:sonar");
    wide = s("horizontal_fov", 2.2689, 0.05, 6.28), high = s("vertical_fov", 0.349, 0.01, 2.8);
    least = s("min_range", 0.5, 0, 1000), most = s("max_range", 30, 0.1, 10000);
    beams = static_cast<uint32_t>(s("beams", 512, 8, 4096)), bins = static_cast<uint32_t>(s("bins", 512, 8, 4096));
    grain = s("speckle", 1, 0, 1), floor = s("noise", 0.02, 0, 1);
    if (least >= most) throw std::runtime_error("the ranges of the sonar make no sense");
    publisher = node.Advertise<gz::msgs::Image>(TopicOf(spec, "/image"));
    if (spec.video) video = spec.video->Tap(PlainName(ShortName(spec.scope)), beams, bins, spec.sensor.UpdateRate(), spec.id);
  }
  bool Wanted() const override { return publisher.HasConnections() || (video && video->Wanted()); }

  void Scan(const RayView &view, const rs_pose &pose) override {
    const Vec3 origin{pose.p[0], pose.p[1], pose.p[2]};
    const auto rotation = RotationOf(pose.q);
    const uint32_t rows = std::clamp(bins, 128u, 1024u);
    std::vector<float> light(size_t{beams} * bins);
    InParts(size_t{beams} * 100, [&](size_t from, size_t to) {  // whole beams
      for (size_t beam = (from + 99) / 100; beam < (to + 99) / 100; ++beam) {
        const double side = wide / 2 - wide * (static_cast<double>(beam) + 0.5) / beams;
        const double shift = std::fmod(static_cast<double>(beam) * 0.618034, 1);  // no rings where the rays meet the ground
        for (uint32_t j = 0; j < rows; ++j) {
          const double up = -high / 2 + high * (j + shift) / rows;
          double facing = 0;
          const double range = view.scene.Cast(origin, Rotate(rotation, {std::cos(up) * std::cos(side), std::cos(up) * std::sin(side), std::sin(up)}), least, most, nullptr, true, &facing);
          if (!std::isfinite(range)) continue;
          const auto bin = std::min(static_cast<uint32_t>((range - least) / (most - least) * bins), bins - 1);
          // Chalk: cos^2 of the angle. The losses with the distance are made up for, as such sonars do.
          light[size_t{bins - 1 - bin} * beams + beam] += static_cast<float>(facing * facing * range / most * bins / rows);
        }
      }
    });
    std::exponential_distribution<float> loud(1);  // many small echoes that add up or cancel out
    std::string data(light.size(), '\0');
    for (size_t i = 0; i < light.size(); ++i) {
      const double power = (light[i] + floor * floor) * (1 - grain + grain * loud(random));
      data[i] = static_cast<char>(static_cast<uint8_t>(std::clamp(std::sqrt(power) * 200, 0.0, 255.0)));
    }
    if (publisher.HasConnections()) {
      gz::msgs::Image image;
      SetTime(image.mutable_header(), view.time);
      SetField(image.mutable_header(), "frame_id", frame);
      image.set_width(beams), image.set_height(bins), image.set_step(beams), image.set_pixel_format_type(gz::msgs::PixelFormatType::L_INT8);
      image.set_data(data);
      publisher.Publish(image);
    }
    if (video && video->Wanted()) {
      std::vector<uint8_t> rgb(data.size() * 3);
      for (size_t i = 0; i < data.size(); ++i) {
        const int v = static_cast<uint8_t>(data[i]);  // copper, as on their screens
        rgb[3 * i] = static_cast<uint8_t>(std::min(255, v * 5 / 4)), rgb[3 * i + 1] = static_cast<uint8_t>(v * 4 / 5), rgb[3 * i + 2] = static_cast<uint8_t>(v / 2);
      }
      video->Frame(view.time, rgb.data());
    }
  }
};

}  // namespace

std::shared_ptr<RaySensor> MakeSonar(const RaySensorSpec &spec) { return std::make_shared<Sonar>(spec); }
std::shared_ptr<RaySensor> MakeImagingSonar(const RaySensorSpec &spec) { return std::make_shared<ImagingSonar>(spec); }

}  // namespace robosim

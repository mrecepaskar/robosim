// A radar as cars carry it (type "custom", gz:type "radar"), which Gazebo does not have. Rays find the
// surfaces; what they send back is summed in cells of distance, speed and direction, as in a real one,
// and every cell above the noise becomes a point with its speed. Rain weakens it a little; fog, smoke,
// dust and dry snow do not. Speeds are along the line of sight, relative to the radar, positive when
// the distance grows; beyond <max_speed> they fold over.
//
// A surface scatters like chalk: its cross section is factor * cos^2 of the angle to the normal for each
// square metre. With the factor 1.5 a metal ball has the cross section pi * r^2, as it does in truth.
// Mirror flashes of flat plates, corner reflectors and echoes over two surfaces are not there.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <mutex>
#include <random>
#include <stdexcept>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/msgs/pointcloud_packed.pb.h>
#include <gz/transport/Node.hh>
#include <gz/transport/TopicUtils.hh>

#include "messages.hpp"
#include "ray_sensors.hpp"

namespace robosim {
namespace {

using gz::math::Pose3d;
using gz::math::Vector3d;

Pose3d From(const rs_pose &p) { return {p.p[0], p.p[1], p.p[2], p.q[0], p.q[1], p.q[2], p.q[3]}; }
Vec3 To(const Vector3d &v) { return {v.X(), v.Y(), v.Z()}; }

constexpr double kThreshold = 13;  // decibels above the noise that an echo needs

struct Radar : RaySensor {
  double wide = 2.0944, high = 0.35, range_min = 0.5, range_max = 150, reach = 100, speed_max = 50;
  double range_step = 0.4, speed_step = 0.1, side_step = 0.035, up_step = 0.0875;
  double range_noise = 0, speed_noise = 0, angle_noise = 0;
  bool fading = true;
  uint32_t columns = 1, rows = 1;
  gz::transport::Node node;
  mutable gz::transport::Node::Publisher publisher;

  explicit Radar(const RaySensorSpec &spec) : RaySensor(spec) {
    const auto sensor = spec.sensor.Element();
    if (!sensor->HasElement("gz:radar")) throw std::runtime_error("a radar needs the element gz:radar");
    const auto e = sensor->GetElement("gz:radar");
    for (const auto &[name, value] : {std::pair{"horizontal_fov", &wide}, {"vertical_fov", &high}, {"min_range", &range_min},
                                      {"max_range", &range_max}, {"reach", &reach}, {"max_speed", &speed_max},
                                      {"range_resolution", &range_step}, {"speed_resolution", &speed_step},
                                      {"horizontal_resolution", &side_step}, {"vertical_resolution", &up_step}}) {
      *value = e->Get<double>(name, *value).first;
      if (!std::isfinite(*value) || *value <= 0) throw std::runtime_error(std::string("a radar needs a positive ") + name);
    }
    if (range_max <= range_min || wide > 2 * M_PI || high >= M_PI) throw std::runtime_error("the ranges or angles of the radar make no sense");
    fading = e->Get<bool>("fading", fading).first;
    if (e->HasElement("noise")) {
      const auto noise = e->GetElement("noise");
      range_noise = noise->Get<double>("range", 0).first, speed_noise = noise->Get<double>("speed", 0).first, angle_noise = noise->Get<double>("angle", 0).first;
    }
    // A ray for every quarter of a degree each way, fewer when that makes more than 60000.
    const double fewer = std::max(1.0, std::sqrt(wide * high / (0.0044 * 0.0044) / 60000));
    columns = static_cast<uint32_t>(std::ceil(wide / (0.0044 * fewer))), rows = static_cast<uint32_t>(std::ceil(high / (0.0044 * fewer)));
    std::string topic = gz::transport::TopicUtils::AsValidTopic(spec.sensor.Topic().empty() ? spec.scope + "/radar" : spec.sensor.Topic());
    if (topic.empty()) throw std::runtime_error("not a valid sensor topic: " + spec.sensor.Topic());
    if (topic[0] != '/') topic = '/' + topic;
    publisher = node.Advertise<gz::msgs::PointCloudPacked>(topic);
  }

  bool Wanted() const override { return publisher.HasConnections(); }
  bool NeedsAllMotion() const override { return true; }

  struct Cell {
    double section = 0, range = 0, speed = 0, side = 0, up = 0;  // the others are sums with the section as weight
  };
  using Key = std::array<int, 4>;

  void Scan(const RayView &view, const rs_pose &pose) override {
    const Pose3d at = From(pose);
    std::unordered_map<rs_id, const rs_pose *> before, now;
    if (view.before && view.before_ns > 0) {
      for (const auto &p : *view.before) before.emplace(p.id, &p.pose);
      for (const auto &p : view.poses) now.emplace(p.id, &p.pose);
    }
    const auto speed_of = [&](rs_id thing, const Vector3d &point) {
      const auto a = before.find(thing), b = now.find(thing);
      if (a == before.end() || b == now.end()) return Vector3d::Zero;
      return (point - From(*a->second).CoordPositionAdd(From(*b->second).Inverse().CoordPositionAdd(point))) / (view.before_ns * 1e-9);
    };
    const Vector3d own = speed_of(id, at.Pos());
    std::mt19937_64 random(static_cast<uint64_t>(view.time) * 0x9e3779b97f4a7c15u ^ id);
    std::uniform_real_distribution<double> even(0, 1);
    const double turn = wide / columns, tilt = high / rows;
    // The grid is shifted a little each time, so that no thin thing stays between the rays for ever.
    const double shift_side = even(random), shift_up = even(random);

    std::mutex mutex;
    std::map<Key, Cell> cells;
    InParts(size_t{columns} * rows, [&](size_t from, size_t to) {
      std::map<Key, Cell> mine;
      for (size_t i = from; i < to; ++i) {
        const double side = -wide / 2 + (static_cast<double>(i % columns) + shift_side) * turn;
        const double up = -high / 2 + (static_cast<double>(i / columns) + shift_up) * tilt;
        const Vector3d way = at.Rot().RotateVector({std::cos(up) * std::cos(side), std::cos(up) * std::sin(side), std::sin(up)});
        rs_id hit = 0;
        double facing = 0;
        const double range = view.scene.Cast(To(at.Pos()), To(way), range_min, range_max, &hit, true, &facing);
        if (!std::isfinite(range) || !hit) continue;
        const auto index = view.marks.index.find(hit);
        const double metal = index == view.marks.index.end() ? 0 : std::clamp<double>(view.marks.visuals[index->second].metallic, 0, 1);
        const double section = 1.5 * (0.3 + 0.7 * metal) * facing * range * range * std::cos(up) * turn * tilt;
        double speed = (speed_of(hit, at.Pos() + way * range) - own).Dot(way);
        speed -= 2 * speed_max * std::floor((speed + speed_max) / (2 * speed_max));
        Cell &cell = mine[{static_cast<int>(std::floor(range / range_step)), static_cast<int>(std::lround(speed / speed_step)),
                           static_cast<int>(std::floor((side + wide / 2) / side_step)), static_cast<int>(std::floor((up + high / 2) / up_step))}];
        cell.section += section, cell.range += section * range, cell.speed += section * speed, cell.side += section * side, cell.up += section * up;
      }
      std::lock_guard lock(mutex);
      for (const auto &[key, c] : mine) {
        Cell &cell = cells[key];
        cell.section += c.section, cell.range += c.range, cell.speed += c.speed, cell.side += c.side, cell.up += c.up;
      }
    });

    // What lies closer together than the resolution is one echo, also across the border of two cells:
    // the strongest ones take in their neighbours.
    std::vector<std::pair<const Key, Cell> *> strongest;
    for (auto &c : cells)
      if (c.second.section > 0) strongest.push_back(&c);
    std::sort(strongest.begin(), strongest.end(), [](const auto *a, const auto *b) { return a->second.section > b->second.section; });
    for (auto *c : strongest) {
      if (c->second.section <= 0) continue;
      const Cell peak = c->second;
      for (int n = 0; n < 81; ++n) {
        const auto other = cells.find({c->first[0] + n % 3 - 1, c->first[1] + n / 3 % 3 - 1, c->first[2] + n / 9 % 3 - 1, c->first[3] + n / 27 - 1});
        if (n == 40 || other == cells.end() || other->second.section <= 0) continue;
        Cell &o = other->second;
        const auto apart = [&](double Cell::*what) { return std::fabs(o.*what / o.section - peak.*what / peak.section); };
        if (apart(&Cell::range) >= range_step || apart(&Cell::speed) >= speed_step || apart(&Cell::side) >= side_step || apart(&Cell::up) >= up_step) continue;
        Cell &to = c->second;
        to.section += o.section, to.range += o.range, to.speed += o.speed, to.side += o.side, to.up += o.up;
        o.section = 0;
      }
    }

    gz::msgs::PointCloudPacked m;
    SetTime(m.mutable_header(), view.time);
    SetField(m.mutable_header(), "frame_id", frame);
    char text[256];
    std::snprintf(text, sizeof text, "%.9g %.9g %.9g %.9g %.9g %.9g %.9g", pose.p[0], pose.p[1], pose.p[2], pose.q[0], pose.q[1], pose.q[2], pose.q[3]);
    SetField(m.mutable_header(), "robosim_pose", text);
    uint32_t offset = 0;
    for (const char *name : {"x", "y", "z", "velocity", "rcs", "snr"}) {
      auto *f = m.add_field();
      f->set_name(name), f->set_offset(offset), f->set_datatype(gz::msgs::PointCloudPacked::Field::FLOAT32), f->set_count(1);
      offset += 4;
    }
    std::normal_distribution<double> noise(0, 1);
    uint32_t count = 0;
    for (const auto &[key, c] : cells) {
      if (c.section <= 0) continue;
      // The parts of a thing add up or cancel out, differently in every scan (Swerling's first case).
      const double section = c.section * (fading ? -std::log1p(-even(random)) : 1);
      if (!(section > 0)) continue;
      double range = c.range / c.section;
      const double snr = kThreshold + 10 * std::log10(section) + 40 * std::log10(reach / range) - 2 * view.air.radar * range;
      if (snr < kThreshold) continue;
      range += range_noise * noise(random);
      const double side = c.side / c.section + angle_noise * noise(random), up = c.up / c.section + angle_noise * noise(random);
      const float point[6] = {static_cast<float>(range * std::cos(up) * std::cos(side)), static_cast<float>(range * std::cos(up) * std::sin(side)),
                              static_cast<float>(range * std::sin(up)), static_cast<float>(c.speed / c.section + speed_noise * noise(random)),
                              static_cast<float>(10 * std::log10(section)), static_cast<float>(snr)};
      m.mutable_data()->append(reinterpret_cast<const char *>(point), sizeof point);
      ++count;
    }
    m.set_width(count), m.set_height(1), m.set_point_step(offset), m.set_row_step(offset * count), m.set_is_dense(true);
    publisher.Publish(m);
  }
};

}  // namespace

std::shared_ptr<RaySensor> MakeRadar(const RaySensorSpec &spec) { return std::make_shared<Radar>(spec); }

}  // namespace robosim

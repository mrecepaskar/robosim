#include "particles.hpp"

#include "found_file.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <optional>
#include <random>

#include <gz/common/Image.hh>
#include <gz/common/Util.hh>
#include <gz/msgs/Utility.hh>
#include <gz/sim/Conversions.hh>
#include <gz/sim/Util.hh>
#include <sdf/Material.hh>
#include <sdf/Pbr.hh>

namespace robosim {

using gz::math::Color;
using gz::math::Vector3d;
using Message = gz::msgs::ParticleEmitter;

namespace {
constexpr size_t kMost = 5000;  // of one emitter, as in Gazebo
}

struct Emitter::Impl {
  struct Born {
    double time;
    Vector3d at, velocity, wind;
    uint32_t seed;
  };
  rs_id id;
  std::mt19937_64 random;
  std::deque<Born> alive;  // the oldest first
  gz::math::Pose3d pose;   // on the link
  int type = Message::POINT;
  Vector3d size{1, 1, 1}, particle{1, 1, 1};
  double rate = 10, duration = 0, lifetime = 5, slowest = 1, fastest = 1, growth = 0, scatter = 0.65;
  bool emitting = false;
  double active = 0;  // seconds since it was switched on
  double owed = 0;    // a part of the next particle
  double raised_at = 0;             // m/s; 0: it does not ask how fast the link is
  bool jet = false;
  double turn = 0, phase = 0;       // seconds of a turn of the nozzle, and where it began
  std::optional<Vector3d> was;      // where the link was
  Color diffuse{1, 1, 1, 1}, start{1, 1, 1, 1}, end{1, 1, 1, 1};
  std::vector<Color> range;  // colours over the life
  std::string texture;

  double Number(double from, double to) { return from + (to - from) * std::uniform_real_distribution<double>(0, 1)(random); }

  Vector3d Place() {
    if (type == Message::POINT) return {};
    for (;;) {
      const Vector3d p(Number(-1, 1), Number(-1, 1), Number(-1, 1));
      if (type == Message::CYLINDER && p.X() * p.X() + p.Y() * p.Y() > 1) continue;
      if (type == Message::ELLIPSOID && p.SquaredLength() > 1) continue;
      return p * size / 2;
    }
  }

  Color At(double age) const {  // 0 ... 1
    if (!range.empty()) {
      const double x = age * static_cast<double>(range.size() - 1);
      const auto i = std::min(static_cast<size_t>(x), range.size() - 1), next = std::min(i + 1, range.size() - 1);
      const auto t = static_cast<float>(x - static_cast<double>(i));
      return range[i] * (1 - t) + range[next] * t;
    }
    const auto t = static_cast<float>(age);
    Color c = start * (1 - t) + end * t;
    // Without a word about its colours smoke neither appears nor ends in an instant.
    c.A(c.A() * static_cast<float>(std::min({1.0, age / 0.05, (1 - age) / 0.3})));
    return c;
  }
};

Emitter::Emitter(rs_id id, const Message &settings, uint64_t seed) : impl_(std::make_unique<Impl>()) {
  impl_->id = id;
  impl_->random.seed(seed);
  Change(settings);
}
Emitter::~Emitter() = default;

void Emitter::Change(const Message &m) {
  Impl &e = *impl_;
  const auto positive = [](double v) { return std::isfinite(v) ? std::max(v, 0.0) : 0.0; };
  const auto lengths = [&](const gz::msgs::Vector3d &v) { return Vector3d(positive(v.x()), positive(v.y()), positive(v.z())); };
  if (m.type() != Message::POINT) e.type = m.type();  // as in Gazebo: a point cannot be told from "not set"
  if (m.has_pose()) e.pose = gz::msgs::Convert(m.pose());
  if (m.has_size()) e.size = lengths(m.size());
  if (m.has_particle_size()) e.particle = lengths(m.particle_size());
  if (m.has_rate()) e.rate = positive(m.rate().data());
  if (m.has_duration()) e.duration = positive(m.duration().data()), e.active = 0;
  if (m.has_emitting()) e.emitting = m.emitting().data(), e.active = 0;
  if (m.has_lifetime()) e.lifetime = positive(m.lifetime().data());
  if (m.has_min_velocity() && m.has_max_velocity()) e.slowest = m.min_velocity().data(), e.fastest = m.max_velocity().data();
  if (m.has_scale_rate()) e.growth = positive(m.scale_rate().data());
  if (m.has_color_start()) e.start = gz::msgs::Convert(m.color_start());
  if (m.has_color_end()) e.end = gz::msgs::Convert(m.color_end());
  if (m.has_particle_scatter_ratio()) e.scatter = std::clamp<double>(m.particle_scatter_ratio().data(), 0, 1);
  for (const auto &d : m.header().data())
    if (d.key() == "particle_scatter_ratio" && d.value_size() > 0) e.scatter = std::clamp(std::strtod(d.value(0).c_str(), nullptr), 0.0, 1.0);
  if (m.has_material()) {
    const auto material = gz::sim::convert<sdf::Material>(m.material());
    e.diffuse = material.Diffuse();
    const auto *pbr = material.PbrMaterial();
    const auto *metal = pbr ? pbr->Workflow(sdf::PbrWorkflowType::METAL) : nullptr;
    e.texture = metal && !metal->AlbedoMap().empty() ? FoundFile(gz::sim::asFullPath(metal->AlbedoMap(), material.FilePath())) : "";
  }
  if (!m.color_range_image().data().empty()) {
    e.range.clear();
    gz::common::Image image;
    const std::string file = gz::common::findFile(m.color_range_image().data());
    if (!file.empty() && image.Load(file) == 0)
      for (unsigned x = 0; x < image.Width(); ++x) e.range.push_back(image.Pixel(x, 0));
  }
}

void Emitter::RaisedAt(double speed) { impl_->raised_at = std::isfinite(speed) ? std::max(speed, 0.0) : 0, impl_->phase = impl_->Number(0, 2 * M_PI); }
void Emitter::Jet(double turn) {
  Impl &e = *impl_;
  e.jet = true, e.turn = std::isfinite(turn) ? turn : 0, e.phase = e.Number(0, 2 * M_PI);
}
bool Emitter::InWind() const { return impl_->raised_at > 0 || impl_->jet; }

void Emitter::Clear() { impl_->alive.clear(), impl_->owed = impl_->active = 0, impl_->was.reset(); }

void Emitter::Step(double from, double to, const gz::math::Pose3d &parent, const Vector3d &wind) {
  Impl &e = *impl_;
  const double speed = e.was && to > from ? (parent.Pos() - *e.was).Length() / (to - from) : 0;
  e.was = parent.Pos();
  while (!e.alive.empty() && e.alive.front().time + e.lifetime <= to) e.alive.pop_front();
  if (!e.emitting || to <= from) return;
  if (e.duration > 0 && e.active >= e.duration) return;
  e.active += to - from;
  if (e.lifetime <= 0) return;
  const auto pose = parent * e.pose;
  double share = 1;
  if (e.raised_at > 0) {  // the ground gives now more, now less: dust comes in billows
    share = std::clamp(speed / e.raised_at, 0.0, 1.0) * (1 + 0.45 * std::sin(2.1 * from + e.phase) + 0.4 * std::sin(5.3 * from + 2 * e.phase));
  }
  e.owed += e.rate * (to - from) * share;
  const double all = e.owed;
  for (; e.owed >= 1; e.owed -= 1) {
    if (e.alive.size() >= kMost) {
      e.owed = 0;
      break;
    }
    // Along x of the emitter, as in Gazebo.
    Vector3d velocity = pose.Rot().RotateVector(Vector3d::UnitX) * e.Number(e.slowest, e.fastest);
    Vector3d carried;
    if (e.raised_at > 0) {  // whirls behind the wheels and in the wind throw each puff its own way
      std::normal_distribution<double> whirl(0, 0.35 + 0.16 * wind.Length());
      velocity += Vector3d(whirl(e.random), whirl(e.random), 0.3 * std::fabs(whirl(e.random))), carried = wind;
    }
    if (e.jet) {
      if (e.turn != 0) velocity = gz::math::Quaterniond(0, 0, e.phase + std::remainder(from / e.turn, 1.0) * 2 * M_PI).RotateVector(velocity);
      velocity += wind * 0.4;  // heavier than dust: in its second in the air a drop takes on a part of the wind
    }
    e.alive.push_back({from + (to - from) * (1 - (e.owed - 1) / std::max(all, 1.0)), pose.CoordPositionAdd(e.Place()), velocity, carried,
                       static_cast<uint32_t>(e.random())});
  }
}

void Emitter::Read(double seconds, ParticleSet &out) const {
  const Impl &e = *impl_;
  rs_emitter view{};
  view.id = e.id;
  view.scatter = e.scatter;
  std::snprintf(view.texture, sizeof view.texture, "%s", e.texture.c_str());
  std::vector<rs_particle> all;
  all.reserve(e.alive.size());
  for (const auto &b : e.alive) {
    const double age = std::max(seconds - b.time, 0.0);
    if (age >= e.lifetime) continue;
    rs_particle p{};
    // The air stops what was thrown up within seconds, and takes it along, slowly at first, because near the ground it is calm.
    const double thrown = e.raised_at > 0 ? 2 * (1 - std::exp(-age / 2)) : age;
    const Vector3d at = b.at + b.velocity * thrown + b.wind * (age - 0.8 * (1 - std::exp(-age))) - Vector3d(0, 0, e.jet ? 4.903 * age * age : 0);
    for (int k = 0; k < 3; ++k) p.p[k] = at[k];
    const double own = e.raised_at > 0 ? 0.55 + 0.9 * (b.seed % 1024) / 1023.0 : 1;  // small thick puffs and large thin ones
    p.size[0] = static_cast<float>((e.particle.X() + e.growth * age) * own);
    p.size[1] = static_cast<float>((e.particle.Y() + e.growth * age) * own);
    p.age = static_cast<float>(age / e.lifetime);
    const Color c = e.At(age / e.lifetime);
    for (int k = 0; k < 4; ++k) p.color[k] = c[k] * e.diffuse[k];
    if (e.raised_at > 0) p.color[3] = static_cast<float>(std::min(p.color[3] / std::sqrt(own), 1.0));
    p.seed = b.seed;
    all.push_back(p);
  }
  out.emitters.push_back(view);
  out.particles.push_back(std::move(all));
}

Smoke::Smoke(const ParticleSet &set) {
  std::vector<Box3> boxes;
  for (const auto &e : set.emitters)
    for (size_t i = 0; i < e.count && e.scatter > 0; ++i) {
      const rs_particle &p = e.particles[i];
      const double radius = (p.size[0] + p.size[1]) / 4;
      if (radius <= 0 || p.color[3] <= 0.004f) continue;
      puffs_.push_back({{p.p[0], p.p[1], p.p[2]}, radius, p.color[3], e.scatter});
      Box3 box;
      for (int k = 0; k < 3; ++k) box.lo[k] = p.p[k] - radius, box.hi[k] = p.p[k] + radius;
      boxes.push_back(box);
    }
  if (!boxes.empty()) bvh_.Build(boxes);
}

double Smoke::Cast(const Vec3 &origin, const Vec3 &dir, double near, double range, uint64_t chance) const {
  if (puffs_.empty()) return range;
  // splitmix64: the same ray at the same time always has the same luck.
  const auto random = [&] {
    uint64_t z = chance += 0x9e3779b97f4a7c15;
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9, z = (z ^ (z >> 27)) * 0x94d049bb133111eb;
    return static_cast<double>((z ^ (z >> 31)) >> 11) * 0x1p-53;
  };
  double sum = 0, ratio = 0, found = range;
  const double end = std::isfinite(range) ? range : 1e6;
  bvh_.Cast(origin, dir, 0, end, [&](uint32_t i, double tmax) {
    const Puff &p = puffs_[i];
    double along = 0, away = 0;
    for (int k = 0; k < 3; ++k) along += (p.center[k] - origin[k]) * dir[k], away += (p.center[k] - origin[k]) * (p.center[k] - origin[k]);
    const double depth = p.radius * p.radius - (away - along * along);
    if (depth <= 0) return tmax;
    const double at = along + (random() - 0.5) * std::sqrt(depth);
    if (at < near || at >= end) return tmax;
    // Thinner towards the edge. Of all puffs on the way one is drawn, by its density.
    const double weight = p.density * depth / (p.radius * p.radius);
    sum += weight;
    if (random() * sum < weight) found = at, ratio = p.ratio;
    return tmax;
  });
  return sum > 0 && random() < ratio * (1 - std::exp(-2 * sum)) ? found : range;
}

}  // namespace robosim

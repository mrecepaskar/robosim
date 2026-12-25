#include "routes.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <mutex>
#include <sstream>

#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/World.hh>
#include <sdf/Box.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Geometry.hh>
#include <sdf/Model.hh>
#include <sdf/Sphere.hh>
#include <sdf/World.hh>

#include "motors.hpp"
#include "words.hpp"

namespace robosim {

using gz::sim::Entity;
namespace components = gz::sim::components;

namespace {
constexpr double kSideways = 2.5, kBrakes = 2.0;  // m/s2 that a careful driver uses
}

Way::Way(const std::vector<std::pair<double, double>> &points, bool loops, double speed, double tight) : loop(loops) {
  using P = std::pair<double, double>;
  std::vector<P> p;
  for (const P &q : points)
    if (p.empty() || std::hypot(q.first - p.back().first, q.second - p.back().second) > 1e-3) p.push_back(q);
  if (loop && p.size() > 1 && std::hypot(p.front().first - p.back().first, p.front().second - p.back().second) < 1e-3) p.pop_back();
  if (p.size() < 2) throw std::runtime_error("route: a way needs two points that differ");
  if (p.size() < 3) loop = false;
  const int n = static_cast<int>(p.size());
  // Corners become curves.
  std::vector<P> line;
  for (int i = 0; i < n; ++i) {
    const P b = p[i];
    if (!loop && (i == 0 || i == n - 1)) {
      line.push_back(b);
      continue;
    }
    const P a = p[(i + n - 1) % n], c = p[(i + 1) % n];
    const double ab = std::hypot(b.first - a.first, b.second - a.second), bc = std::hypot(c.first - b.first, c.second - b.second);
    const double ux = (b.first - a.first) / ab, uy = (b.second - a.second) / ab, vx = (c.first - b.first) / bc, vy = (c.second - b.second) / bc;
    const double turn = std::atan2(ux * vy - uy * vx, ux * vx + uy * vy);
    // A curve of the second degree is sharper in its middle than the circle that touches the same lines.
    const double cut = std::min({1.6 * tight * std::tan(std::min(std::fabs(turn), 2.6) / 2) + 0.2 * tight, 0.48 * ab, 0.48 * bc});
    if (std::fabs(turn) < 0.02) {
      line.push_back(b);
      continue;
    }
    for (int k = 0; k <= 12; ++k) {
      const double t = k / 12.0, s = 1 - t;
      line.push_back({s * s * (b.first - ux * cut) + 2 * s * t * b.first + t * t * (b.first + vx * cut), s * s * (b.second - uy * cut) + 2 * s * t * b.second + t * t * (b.second + vy * cut)});
    }
  }
  if (loop) line.push_back(line.front());
  // Places at even distances.
  double total = 0;
  for (size_t i = 1; i < line.size(); ++i) total += std::hypot(line[i].first - line[i - 1].first, line[i].second - line[i - 1].second);
  length = total;
  const int count = std::clamp(static_cast<int>(std::ceil(total / (0.25 * tight))), 8, 200000);
  double at = 0;
  size_t k = 1;
  for (int i = 0; i <= count; ++i) {
    const double want = total * i / count;
    double piece = std::hypot(line[k].first - line[k - 1].first, line[k].second - line[k - 1].second);
    while (k + 1 < line.size() && at + piece < want) at += piece, ++k, piece = std::hypot(line[k].first - line[k - 1].first, line[k].second - line[k - 1].second);
    const double t = piece > 0 ? std::clamp((want - at) / piece, 0.0, 1.0) : 0;
    places.push_back({line[k - 1].first + t * (line[k].first - line[k - 1].first), line[k - 1].second + t * (line[k].second - line[k - 1].second), want, speed});
  }
  const double step = total / count;
  const auto place = [&](int i) -> Place & { return places[loop ? (i % count + count) % count : std::clamp(i, 0, count)]; };
  for (int i = 0; i <= count; ++i) {
    const Place &a = place(i - 2), &b = place(i), &c = place(i + 2);
    const double turn = std::fabs(std::remainder(std::atan2(c.y - b.y, c.x - b.x) - std::atan2(b.y - a.y, b.x - a.x), 2 * M_PI));
    if (&a != &b && &b != &c) places[i].fastest = std::min(speed, std::sqrt(kSideways * 2 * step / std::max(turn, 1e-6)));
  }
  if (!loop) places.back().fastest = 0;
  // Brakes are put on in time, before the curve; on a loop its end knows its beginning.
  for (int round = 0; round < (loop ? 2 : 1); ++round) {
    if (loop) places[count].fastest = places[0].fastest = std::min(places[count].fastest, places[0].fastest);
    for (int i = count - 1; i >= 0; --i) places[i].fastest = std::min(places[i].fastest, std::sqrt(places[i + 1].fastest * places[i + 1].fastest + 2 * kBrakes * step));
  }
}

Way::Place Way::At(double along) const {
  along = loop ? along - std::floor(along / length) * length : std::clamp(along, 0.0, length);
  const double i = along / length * static_cast<double>(places.size() - 1);
  const size_t a = std::min(static_cast<size_t>(i), places.size() - 2);
  const double t = i - static_cast<double>(a);
  const Place &p = places[a], &q = places[a + 1];
  return {p.x + t * (q.x - p.x), p.y + t * (q.y - p.y), along, p.fastest + t * (q.fastest - p.fastest)};
}

double Way::Nearest(double x, double y, double from, double most) const {
  const double step = length / static_cast<double>(places.size() - 1);
  double best = from, least = std::numeric_limits<double>::infinity();
  for (double s = from; s <= from + std::min(most, length); s += step) {
    const Place p = At(s);
    if (const double d = std::hypot(p.x - x, p.y - y); d < least - 1e-9) least = d, best = s;
  }
  // Between two places, too.
  for (double s = std::max(best - step, from), end = best + step; s <= end; s += step / 16) {
    const Place p = At(s);
    if (const double d = std::hypot(p.x - x, p.y - y); d < least - 1e-9) least = d, best = s;
  }
  return loop ? best : std::min(best, length);
}

struct Routes::Impl {
  Drive drive;
  Ahead ahead;
  struct One {
    std::string model, points;
    double speed = 5;
    bool loop = true, heeds = true, told = false;
    // While it runs.
    std::shared_ptr<const Way> way;
    Entity id = gz::sim::kNullEntity;
    double tight = 1, front = 0.5, wide = 0.5, eye = 0.3;  // metres: circle, nose, half width, height of the eye
    double at = -1, now = 0;
    bool over = false, waits = false;
    double x = 0, y = 0, off = 0;
    std::string error, before;  // before: what it waits for

    std::string Words() const {
      std::ostringstream out;
      out << "model=" << Quoted(model) << " points=\"" << points << "\" speed=" << speed << " loop=" << (loop ? "yes" : "no") << " heeds=" << (heeds ? "yes" : "no");
      return out.str();
    }
  };
  std::mutex mutex;
  std::map<std::string, One> all;  // by the name of the model
  std::map<std::string, bool> stopped;
  bool changed = false, reread = true;
  int64_t last = -1;

  static std::vector<std::pair<double, double>> Points(const std::string &text) {
    std::vector<std::pair<double, double>> out;
    std::istringstream in(text);
    for (std::string one; in >> one;) {
      double x = 0, y = 0;
      char rest = 0;
      if (std::sscanf(one.c_str(), "%lf,%lf%c", &x, &y, &rest) != 2 || !std::isfinite(x) || !std::isfinite(y)) throw std::runtime_error("route: points are \"X,Y X,Y ...\" in metres, not " + one);
      out.push_back({x, y});
    }
    return out;
  }

  static One Read(const std::vector<Word> &words, One one) {
    for (const Word &w : words) {
      if (w.key == "model") one.model = w.text;
      else if (w.key == "points") one.points = w.text;
      else if (w.key == "speed") one.speed = w.Number(0.05, 60);
      else if (w.key == "loop") one.loop = w.Yes();
      else if (w.key == "heeds") one.heeds = w.Yes();
      else throw std::runtime_error("route: there is no " + w.key + "; there are model, points, speed, loop, heeds and stop");
    }
    Way(Points(one.points), one.loop, one.speed, 1);  // throws what is wrong with it
    one.way.reset(), one.at = -1, one.over = false;
    return one;
  }
};

Routes::Routes(Drive drive, Ahead ahead) : impl_(std::make_unique<Impl>()) { impl_->drive = std::move(drive), impl_->ahead = std::move(ahead); }
Routes::~Routes() = default;

void Routes::ReadScene(const gz::sim::EntityComponentManager &ecm) {
  Impl &m = *impl_;
  std::lock_guard lock(m.mutex);
  // What was told while it ran counts more than the files.
  const auto read = [&](const sdf::ElementPtr &e, const std::string &model) {
    if (!e || !e->HasElement("robosim:route")) return;
    for (auto r = e->FindElement("robosim:route"); r; r = r->GetNextElement("robosim:route")) try {
        std::vector<Word> words;
        for (size_t i = 0; i < r->GetAttributeCount(); ++i) words.push_back({r->GetAttribute(static_cast<unsigned>(i))->GetKey(), r->GetAttribute(static_cast<unsigned>(i))->GetAsString()});
        Impl::One one;
        one.model = model;
        one = Impl::Read(words, one);
        if (!m.all.count(one.model) && !m.stopped.count(one.model)) m.all[one.model] = one;
      } catch (const std::exception &error) {
        std::fprintf(stderr, "[robosim] %s\n", error.what());
      }
  };
  if (const auto *world = ecm.Component<components::WorldSdf>(gz::sim::worldEntity(ecm))) read(world->Data().Element(), "");
  ecm.Each<components::Model, components::ModelSdf, components::Name>([&](const Entity &, const auto *, const auto *sdf, const auto *name) {
    read(sdf->Data().Element(), name->Data());
    return true;
  });
  for (auto &[name, one] : m.all) one.id = gz::sim::kNullEntity;  // look for them again
}

void Routes::PostUpdate(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm) {
  Impl &m = *impl_;
  std::lock_guard lock(m.mutex);
  if (info.paused || m.all.empty()) return;
  const int64_t time = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
  if (time < m.last)
    for (auto &[name, one] : m.all) one.at = -1, one.over = false;
  if (time >= m.last && time - m.last < 50'000'000) return;  // 20 times a second
  const double passed = m.last < 0 || time < m.last ? 0.05 : (time - m.last) * 1e-9;
  m.last = time;
  for (auto &[name, one] : m.all) try {
      if (one.id == gz::sim::kNullEntity || !ecm.HasEntity(one.id)) {
        one.id = ecm.EntityByComponents(components::Model(), components::Name(name), components::ParentEntity(gz::sim::worldEntity(ecm)));
        if (one.id == gz::sim::kNullEntity) {
          one.error = "there is no model " + name;
          continue;
        }
        // How it is built: the smallest circle from the distance of its axles, the nose from its collisions.
        double axles = 0, wheels = 0;
        double front = 0, wide = 0, high = 0;
        const auto base = gz::sim::worldPose(one.id, ecm);
        for (const Entity id : ecm.Descendants(one.id)) {
          if (const auto *plugins = ecm.Component<components::SystemPluginInfo>(id))
            for (const auto &p : plugins->Data().plugins()) {
              if (p.name().find("AckermannSteering") != std::string::npos) axles = std::max(axles, NumberIn(p.innerxml(), "wheel_base", 1) / std::tan(std::clamp(NumberIn(p.innerxml(), "steering_limit", 0.5), 0.1, 1.2)));
              wheels = std::max(wheels, NumberIn(p.innerxml(), "wheel_separation", 0));
            }
          const auto *shape = ecm.Component<components::Collision>(id) ? ecm.Component<components::Geometry>(id) : nullptr;
          if (!shape) continue;
          const auto *b = shape->Data().BoxShape();
          const double r = shape->Data().CylinderShape() ? std::max(shape->Data().CylinderShape()->Radius(), shape->Data().CylinderShape()->Length() / 2) : shape->Data().SphereShape() ? shape->Data().SphereShape()->Radius() : 0.05;
          const gz::math::Vector3d half = b ? b->Size() / 2 : gz::math::Vector3d(r, r, r);
          const auto pose = base.Inverse() * gz::sim::worldPose(id, ecm);
          for (int k = 0; k < 8; ++k) {
            const auto c = pose.CoordPositionAdd({k & 1 ? half.X() : -half.X(), k & 2 ? half.Y() : -half.Y(), k & 4 ? half.Z() : -half.Z()});
            front = std::max(front, c.X()), wide = std::max(wide, std::fabs(c.Y())), high = std::max(high, c.Z());
          }
        }
        one.tight = std::max(axles > 0 ? axles : wheels, 0.4), one.front = front, one.wide = wide, one.eye = std::max(0.4 * high, 0.05);
        one.way.reset();
      }
      if (!one.way) one.way = std::make_shared<const Way>(Impl::Points(one.points), one.loop, one.speed, one.tight), one.at = -1, one.over = false;
      const Way &way = *one.way;
      const auto pose = gz::sim::worldPose(one.id, ecm);
      const double yaw = pose.Rot().Yaw(), x = pose.X(), y = pose.Y();
      if (one.at < 0) one.at = way.Nearest(x, y, 0, way.length), one.now = 0;
      else one.at = way.Nearest(x, y, one.at, std::max(4 * one.tight, 2 * one.speed));
      if (way.loop && one.at >= way.length) one.at -= way.length;
      const auto here = way.At(one.at);
      one.x = x, one.y = y, one.off = std::hypot(here.x - x, here.y - y), one.error.clear();
      if (one.over || (!way.loop && one.at >= way.length - 0.05 * one.tight - 0.02)) {
        if (!one.over || one.now > 0) m.drive(one.id, 0, 0);
        one.over = true, one.now = 0;
        continue;
      }
      // It steers for a place of its way some metres ahead.
      const double look = std::max(0.75 * one.tight, 0.7 * one.now) + 0.5 * one.off;
      auto goal = way.At(one.at + look);
      if (!way.loop && one.at + look > way.length) {  // beyond the end straight on
        const auto a = way.At(way.length - 0.2 * one.tight), b = way.At(way.length);
        const double more = (one.at + look - way.length) / std::max(std::hypot(b.x - a.x, b.y - a.y), 1e-6);
        goal.x = b.x + more * (b.x - a.x), goal.y = b.y + more * (b.y - a.y);
      }
      const double dx = goal.x - x, dy = goal.y - y, far = std::max(std::hypot(dx, dy), 1e-3);
      const double to = std::remainder(std::atan2(dy, dx) - yaw, 2 * M_PI);
      double bend = std::fabs(to) > M_PI / 2 ? std::copysign(1 / one.tight, to) : 2 * std::sin(to) / far;
      bend = std::clamp(bend, -1 / one.tight, 1 / one.tight);
      double wish = std::min(here.fastest, std::sqrt(kSideways / std::max(std::fabs(bend), 1e-3)));
      if (!way.loop) wish = std::max(wish, std::min(0.3, one.speed));  // up to the very end
      // Something in the way: three looks from the nose, as far as the brakes need and two metres more.
      one.waits = false, one.before.clear();
      Entity what = gz::sim::kNullEntity;
      if (one.heeds) {
        const double need = one.now * one.now / (2 * 1.5 * kBrakes) + 0.3 * one.now + std::max(0.4 * one.tight, 0.4);
        double free = need;
        for (const double s : {-0.9, 0.0, 0.9}) {
          const auto from = pose.CoordPositionAdd({one.front * 0.98, s * one.wide, one.eye});
          const double angle = yaw + std::clamp(bend * need / 2, -0.6, 0.6);
          const double f[3] = {from.X(), from.Y(), from.Z()}, w[3] = {std::cos(angle), std::sin(angle), 0};
          Entity found = gz::sim::kNullEntity;
          if (const double at = m.ahead(one.id, f, w, need, found); at < free) free = at, what = found;
        }
        if (free < need) {
          const double left = free - std::max(0.25 * one.tight, 0.25);
          wish = left <= 0 ? 0 : std::min(wish, std::sqrt(2 * 1.5 * kBrakes * left) * 0.8), one.waits = wish < 0.05;
          if (const auto name = ecm.ComponentData<gz::sim::components::Name>(what); one.waits && name) one.before = *name;
        }
      }
      one.now = std::clamp(wish, 0.0, one.now + kBrakes * passed);
      m.drive(one.id, one.now, one.now * bend);
    } catch (const std::exception &error) {
      one.error = error.what();
    }
}

std::string Routes::Tell(const std::string &text) {
  Impl &m = *impl_;
  std::lock_guard lock(m.mutex);
  std::vector<Word> words = Words(text), about;
  std::string stop, model;
  for (const Word &w : words) {
    if (w.key == "stop") stop = w.text.empty() ? "all" : w.text;
    else about.push_back(w);
    if (w.key == "model") model = w.text;
  }
  if (!stop.empty()) {
    bool any = stop == "all";
    for (auto it = m.all.begin(); it != m.all.end();) {
      if (stop != "all" && it->first != stop) { ++it; continue; }
      if (it->second.id != gz::sim::kNullEntity) try { m.drive(it->second.id, 0, 0); } catch (const std::exception &) {}
      m.stopped[it->first] = true, m.changed = any = true, it = m.all.erase(it);
    }
    if (!any) throw std::runtime_error("route: " + stop + " has none");
  }
  if (about.size() > (model.empty() ? 0u : 1u)) {
    if (model.empty()) throw std::runtime_error("route: model=... is missing");
    const auto old = m.all.find(model);
    Impl::One one = old == m.all.end() ? Impl::One{} : old->second;
    one = Impl::Read(about, one);
    if (one.id != gz::sim::kNullEntity) m.drive(one.id, 0, 0);  // throws when nothing drives it
    m.all[model] = one, m.stopped.erase(model), m.changed = true;
  }
  std::ostringstream out;
  out.precision(5);
  std::string names;
  for (const auto &[name, one] : m.all) names += (names.empty() ? "" : " ") + name;
  if (model.empty()) {
    out << "routes=\"" << names << '"';
    return out.str();
  }
  const auto one = m.all.find(model);
  if (one == m.all.end()) return "model=" + Quoted(model) + " route=no";
  const Impl::One &o = one->second;
  out << o.Words() << " length=" << (o.way ? o.way->length : 0) << " along=" << std::max(o.at, 0.0) << " x=" << o.x << " y=" << o.y << " off=" << o.off << " now=" << o.now
      << " state=" << (!o.error.empty() ? "error" : o.over ? "there" : o.waits ? "waits" : "drives");
  if (!o.before.empty()) out << " before=" << Quoted(o.before);
  if (!o.error.empty()) out << " error=\"" << o.error << '"';
  return out.str();
}

bool Routes::Changed(std::vector<std::string> &routes) {
  std::lock_guard lock(impl_->mutex);
  if (!impl_->changed) return false;
  impl_->changed = false;
  for (const auto &[name, one] : impl_->all) routes.push_back(one.Words());
  return true;
}

}  // namespace robosim

#include "strips.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <string>

#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/World.hh>

namespace robosim {
namespace {

using namespace gz::sim;

int32_t Makes(const sdf::ElementPtr &e) {
  const auto text = e->GetAttribute("makes");
  return text && text->GetAsString() == "soil" ? RS_STRIP_SOIL : RS_STRIP_STUBBLE;
}

double Number(const sdf::ElementPtr &e, const char *name, double other) {
  double v = other;
  if (const auto text = e->GetAttribute(name)) text->Get(v);
  return std::isfinite(v) ? v : other;
}

}  // namespace

void Strips::Add(const rs_strip &strip) {
  if (strips_.size() >= RS_STRIPS) strips_.erase(strips_.begin()), ++gone_;
  strips_.push_back(strip);
  ++version_;
}

void Strips::ReadScene(const EntityComponentManager &ecm) {
  std::lock_guard lock(mutex_);
  if (!world_read_) {
    const auto *world = ecm.Component<components::WorldSdf>(worldEntity(ecm));
    const auto root = world ? world->Data().Element() : nullptr;
    world_read_ = root != nullptr;
    if (root && root->HasElement("robosim:worked"))
      for (auto e = root->FindElement("robosim:worked"); e; e = e->GetNextElement("robosim:worked")) {
        const auto points = e->GetAttribute("points");
        std::istringstream in(points ? points->GetAsString() : "");
        rs_strip s{};
        s.width = Number(e, "width", 3), s.makes = Makes(e);
        double x, y, from[2];
        char comma;
        for (bool first = true; in >> x >> comma >> y; first = false) {
          if (!first) s.a[0] = from[0], s.a[1] = from[1], s.b[0] = x, s.b[1] = y, before_.push_back(s);
          from[0] = x, from[1] = y;
        }
      }
    for (const auto &s : before_) Add(s);
  }
  std::vector<Tool> now;
  ecm.Each<components::Model, components::ModelSdf>([&](const Entity &id, const auto *, const auto *sdf) {
    const auto root = sdf->Data().Element();
    if (!root || !root->HasElement("robosim:works")) return true;
    for (auto e = root->FindElement("robosim:works"); e; e = e->GetNextElement("robosim:works")) {
      Tool t{id, std::clamp(Number(e, "width", 3), 0.1, 40.0), Number(e, "at", 0), Makes(e)};
      for (const auto &old : tools_)
        if (old.model == id && old.at == t.at && old.width == t.width) t = old;
      now.push_back(t);
    }
    return true;
  });
  tools_ = std::move(now);
}

void Strips::PostUpdate(const UpdateInfo &info, const EntityComponentManager &ecm) {
  if (info.dt < std::chrono::steady_clock::duration::zero()) {  // the world begins again
    std::lock_guard lock(mutex_);
    strips_.clear();
    for (auto &t : tools_) t.strip = -1, t.known = false;
    for (const auto &s : before_) Add(s);
    ++version_;
    return;
  }
  if (info.paused || tools_.empty()) return;
  std::lock_guard lock(mutex_);
  for (auto &t : tools_) {
    const auto pose = worldPose(t.model, ecm);
    const auto p = pose.CoordPositionAdd({t.at, 0, 0});
    if (!t.known) {
      t.was[0] = p.X(), t.was[1] = p.Y(), t.known = true;
      continue;
    }
    const double dx = p.X() - t.was[0], dy = p.Y() - t.was[1], far = std::hypot(dx, dy);
    if (far < 0.25) continue;
    const auto ahead = pose.Rot().RotateVector({1, 0, 0});
    const bool forward = dx * ahead.X() + dy * ahead.Y() > 0;
    if (far > 5 || !forward) {  // it was put elsewhere, or drives back over what it has done
      t.strip = -1, t.was[0] = p.X(), t.was[1] = p.Y();
      continue;
    }
    if (rs_strip *s = t.strip >= gone_ ? &strips_[t.strip - gone_] : nullptr) {
      // The same strip as long as its line stays within 12 cm of the way that was driven.
      const double ex = p.X() - s->a[0], ey = p.Y() - s->a[1], e = std::hypot(ex, ey);
      if (e < 4) t.begins[0] = ex / e, t.begins[1] = ey / e;
      const bool straight = std::fabs(ex * dy - ey * dx) < 0.105 * e * far && std::fabs(t.begins[0] * ey - t.begins[1] * ex) < 0.48;
      if (ex * dx + ey * dy > 0 && straight) {
        s->b[0] = p.X(), s->b[1] = p.Y(), ++version_, t.was[0] = p.X(), t.was[1] = p.Y();
        continue;
      }
    }
    rs_strip s{};
    s.a[0] = t.was[0], s.a[1] = t.was[1], s.b[0] = p.X(), s.b[1] = p.Y(), s.width = t.width, s.makes = t.makes;
    Add(s);
    t.strip = gone_ + static_cast<int64_t>(strips_.size()) - 1, t.was[0] = p.X(), t.was[1] = p.Y();
  }
}

uint32_t Strips::Read(rs_strip *out, uint32_t most, uint64_t *version) const {
  std::lock_guard lock(mutex_);
  if (version) *version = version_;
  if (out) std::copy_n(strips_.begin(), std::min<size_t>(most, strips_.size()), out);
  return static_cast<uint32_t>(strips_.size());
}

}  // namespace robosim

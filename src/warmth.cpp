#include "warmth.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <vector>

#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/JointType.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Visual.hh>
#include <sdf/Link.hh>
#include <sdf/Model.hh>
#include <sdf/Visual.hh>

#include "motors.hpp"
#include "words.hpp"

namespace robosim {

using gz::sim::Entity;
using gz::sim::kNullEntity;
namespace components = gz::sim::components;

struct Warmth::Impl {
  enum By { kMotor, kEngine, kTyre, kAlways };
  struct Thing {
    rs_id visual = 0;
    By by = kEngine;
    Entity model = kNullEntity;
    Motor motor;
    double to = 40, after = 240, share = 0;  // kelvin, seconds, 0 to 1
  };
  struct Body {
    gz::math::Vector3d place;
    double speed = 0, moved = -1e9;  // when it moved last
    bool known = false;
  };
  std::vector<Thing> things;
  std::map<Entity, Body> bodies;
  std::shared_ptr<const Warm> now;
  int64_t last = -1;
};

Warmth::Warmth() : impl_(std::make_unique<Impl>()) {}
Warmth::~Warmth() = default;
std::shared_ptr<const Warm> Warmth::Now() const { return impl_->now; }

void Warmth::ReadScene(const gz::sim::EntityComponentManager &ecm) {
  Impl &m = *impl_;
  std::unordered_map<rs_id, double> before;
  for (const auto &t : m.things) before[t.visual] = t.share;
  m.things.clear();
  const auto name_of = [&](Entity id) {
    const auto *n = ecm.Component<components::Name>(id);
    std::string s = n ? n->Data() : "";
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return std::tolower(c); });
    return s;
  };
  const auto add = [&](Impl::Thing t) {
    if (t.visual == kNullEntity || std::any_of(m.things.begin(), m.things.end(), [&](const auto &o) { return o.visual == t.visual; })) return;
    if (const auto old = before.find(t.visual); old != before.end()) t.share = old->second;
    m.bodies[t.model];
    m.things.push_back(t);
  };
  // What models say themselves counts first.
  ecm.Each<components::Model, components::ModelSdf>([&](const Entity &id, const auto *, const auto *sdf) {
    for (uint64_t i = 0; i < sdf->Data().LinkCount(); ++i) {
      const auto *link = sdf->Data().LinkByIndex(i);
      for (uint64_t k = 0; link && k < link->VisualCount(); ++k) {
        const auto e = link->VisualByIndex(k)->Element();
        if (!e || !e->HasElement("robosim:warms")) continue;
        try {
          Impl::Thing t;
          t.model = gz::sim::topLevelModel(id, ecm);
          const auto s = e->FindElement("robosim:warms");
          for (size_t a = 0; a < s->GetAttributeCount(); ++a) {
            const Word w{s->GetAttribute(static_cast<unsigned>(a))->GetKey(), s->GetAttribute(static_cast<unsigned>(a))->GetAsString()};
            if (w.key == "to") t.to = w.Number(-100, 2000);
            else if (w.key == "after") t.after = w.Number(0.01, 1e6);
            else if (w.key == "from") t.share = w.Number(0, 1);
            else if (w.key == "by" && w.text == "engine") t.by = Impl::kEngine;
            else if (w.key == "by" && w.text == "tyre") t.by = Impl::kTyre;
            else if (w.key == "by" && w.text == "always") t.by = Impl::kAlways;
            else if (w.key != "by" || w.text != "motor") throw std::runtime_error("robosim:warms has by (engine, motor, tyre, always), to, after and from, not " + w.key + "=" + w.text);
            else t.by = Impl::kMotor;
          }
          const Entity own = ecm.EntityByComponents(components::Link(), components::ParentEntity(id), components::Name(link->Name()));
          t.visual = ecm.EntityByComponents(components::Visual(), components::ParentEntity(own), components::Name(link->VisualByIndex(k)->Name()));
          if (t.by == Impl::kMotor)
            if (const auto *plugins = ecm.Component<components::SystemPluginInfo>(id))
              for (const auto &p : plugins->Data().plugins())
                if (const Motor motor = MotorOf(ecm, id, p); motor.joint != kNullEntity && (motor.link == own || t.motor.joint == kNullEntity)) t.motor = motor;
          add(t);
        } catch (const std::exception &error) {
          std::fprintf(stderr, "[robosim] %s\n", error.what());
        }
      }
    }
    return true;
  });
  ecm.Each<components::Model, components::SystemPluginInfo>([&](const Entity &id, const auto *, const auto *plugins) {
    const Entity top = gz::sim::topLevelModel(id, ecm);
    for (const auto &p : plugins->Data().plugins()) {
      if (const Motor motor = MotorOf(ecm, id, p); motor.joint != kNullEntity) {
        const auto axis = gz::sim::worldPose(motor.link, ecm);
        for (const Entity part : ecm.Descendants(top)) {
          if (!ecm.Component<components::Visual>(part)) continue;
          const std::string name = name_of(part);
          if (name.find("motor") == std::string::npos && name.find("bell") == std::string::npos) continue;
          // On the rotor itself, or below it on the arm.
          const auto at = axis.Inverse().CoordPositionAdd(gz::sim::worldPose(part, ecm).Pos());
          if (ecm.ParentEntity(part) != motor.link && (at - motor.axis * at.Dot(motor.axis)).Length() > 0.03) continue;
          Impl::Thing t;
          t.visual = part, t.by = Impl::kMotor, t.model = top, t.motor = motor, t.to = 75, t.after = 100;
          add(t);
        }
      }
      const std::string &kind = p.name();
      if (kind.find("DiffDrive") == std::string::npos && kind.find("AckermannSteering") == std::string::npos && kind.find("MecanumDrive") == std::string::npos) continue;
      for (const Entity joint : ecm.Descendants(id)) {
        const auto *axis = ecm.Component<components::JointAxis>(joint);
        const auto *child = ecm.Component<components::ChildLinkName>(joint);
        if (!axis || !child || axis->Data().Upper() - axis->Data().Lower() < 1e6) continue;
        const Entity wheel = ecm.EntityByComponents(components::Link(), components::ParentEntity(ecm.ParentEntity(joint)), components::Name(child->Data()));
        for (const Entity part : ecm.EntitiesByComponents(components::Visual(), components::ParentEntity(wheel))) {
          Impl::Thing t;
          t.visual = part, t.by = Impl::kTyre, t.model = top, t.to = 25, t.after = 400;
          add(t);
        }
      }
    }
    return true;
  });
  m.last = -1;  // tell the new ones at once
}

void Warmth::PostUpdate(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm) {
  Impl &m = *impl_;
  if (m.things.empty()) return m.now.reset();
  const int64_t time = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
  if (m.last >= 0 && time >= m.last && time - m.last < 200'000'000) return;
  const double passed = m.last < 0 || time < m.last ? 0 : (time - m.last) * 1e-9, seconds = time * 1e-9;
  if (time < m.last)
    for (auto &[id, b] : m.bodies) b.known = false, b.moved = -1e9;
  m.last = time;
  for (auto &[id, b] : m.bodies) {
    if (!ecm.HasEntity(id)) continue;
    const auto place = gz::sim::worldPose(id, ecm).Pos();
    if (b.known && passed > 0) b.speed = std::min((place - b.place).Length() / passed, 100.0);
    if (b.speed > 0.1) b.moved = seconds;
    b.place = place, b.known = true;
  }
  auto now = std::make_shared<Warm>();
  for (auto &t : m.things) {
    const auto &b = m.bodies[t.model];
    double work = 1;
    if (t.by == Impl::kMotor) work = t.motor.joint == kNullEntity ? 0 : std::pow(std::min(t.motor.Speed(ecm) / t.motor.fastest, 1.2), 3);
    else if (t.by == Impl::kTyre) work = std::min(b.speed / 25, 1.0);
    else if (t.by == Impl::kEngine) work = seconds - b.moved < 60 ? 0.7 + 0.3 * std::min(b.speed / 25, 1.0) : 0;  // it goes on for a minute
    // Without its fan and the wind of its propeller it cools more slowly than it got warm.
    t.share += (work - t.share) * (1 - std::exp(-passed / (work < t.share && work < 0.05 ? 2.5 * t.after : t.after)));
    (*now)[t.visual] = static_cast<float>(t.to * t.share);
  }
  m.now = std::move(now);
}

}  // namespace robosim

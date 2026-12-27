#include "launcher.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <map>
#include <mutex>
#include <sstream>
#include <stdexcept>

#include <gz/msgs/actuators.pb.h>
#include <gz/sim/Link.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Gravity.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/CanonicalLink.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Static.hh>
#include <gz/transport/Node.hh>
#include <sdf/Model.hh>

#include "words.hpp"

namespace robosim {

using gz::math::Pose3d;
using gz::math::Quaterniond;
using gz::math::Vector3d;
using gz::sim::Entity;
using gz::sim::EntityComponentManager;
namespace components = gz::sim::components;

namespace {

constexpr double kLift = 1.5, kHold = 1.0;  // s that it is lifted and then held still
const char *const kPhases[] = {"waits", "lifted", "held", "thrown", "flies"};

struct Launch {
  Entity model = 0, link = 0;
  double speed = 14, pitch = 15, height = 1.7, length = 1.6;  // m/s, degrees, m above where it lay, m of the way
  bool automatic = true;
  enum { kWaits, kLifted, kHeld, kThrown, kFlies } phase = kWaits;
  double since = 0;    // s in this phase
  double turning = 0;  // s that the motor has been told to turn, or not to when negative
  bool now = false, known = false;
  double mass = 0;
  Pose3d from;          // where it lay
  Vector3d last;        // where its centre of mass was
  Quaterniond last_way;
  double yaw = 0;
  std::shared_ptr<std::atomic<bool>> told = std::make_shared<std::atomic<bool>>(false);
};

double Number(const sdf::ElementPtr &e, const char *key, double fallback, double least, double most) {
  const auto a = e->GetAttribute(key);
  double v = fallback;
  if (a && !a->GetAsString().empty()) v = std::strtod(a->GetAsString().c_str(), nullptr);
  return std::isfinite(v) ? std::clamp(v, least, most) : fallback;
}

}  // namespace

struct Launchers::Impl {
  std::mutex mutex;
  std::map<std::string, Launch> all;
  gz::transport::Node node;

  static double Smooth(double t) { return t = std::clamp(t, 0.0, 1.0), t * t * (3 - 2 * t); }

  void Step(Launch &l, double dt, EntityComponentManager &ecm) {
    const auto *inertial = ecm.Component<components::Inertial>(l.link);
    if (!inertial) return;
    const bool told = l.told->load();
    l.turning = told ? std::max(l.turning, 0.0) + dt : std::min(l.turning, 0.0) - dt;
    const Pose3d base = worldPose(l.link, ecm);
    const Pose3d centre = base * inertial->Data().Pose();
    const Vector3d speed = l.known ? (centre.Pos() - l.last) / dt : Vector3d::Zero;
    Vector3d rate;
    if (l.known) {
      Quaterniond d = base.Rot() * l.last_way.Inverse();
      if (d.W() < 0) d = -d;
      rate = Vector3d(d.X(), d.Y(), d.Z()) * (2 / dt);
    }
    l.last = centre.Pos(), l.last_way = base.Rot();
    if (!l.known) {
      l.known = true;
      return;
    }
    l.since += dt;
    const auto begin = [&](auto phase) { l.phase = phase, l.since = 0; };
    if (l.phase == Launch::kFlies) {  // over, once it lies still with its motor off
      if (l.turning < -2 && speed.Length() < 0.5) begin(Launch::kWaits);
      l.now = false;
      return;
    }
    if (l.phase == Launch::kWaits) {
      const bool go = l.now || (l.automatic && l.turning > 1 && speed.Length() < 1);
      l.now = false;
      if (!go) return;
      l.from = centre, l.yaw = base.Rot().Yaw(), l.mass = 0;
      const Entity top = topLevelModel(l.link, ecm);
      ecm.Each<components::Link, components::Inertial>([&](const Entity &id, const auto *, const auto *i) {
        if (topLevelModel(id, ecm) == top) l.mass += i->Data().MassMatrix().Mass();
        return true;
      });
      begin(Launch::kLifted);
    }
    // Whoever holds it lets go when the autopilot gives up.
    if (l.phase != Launch::kThrown && l.automatic && l.turning < -0.5 && l.since > 0.5) return begin(Launch::kFlies);

    const double up = l.pitch * M_PI / 180;
    const Vector3d way(std::cos(up) * std::cos(l.yaw), std::cos(up) * std::sin(l.yaw), std::sin(up));
    const Vector3d held = l.from.Pos() + Vector3d(0, 0, l.height);
    const auto *gravity = ecm.Component<components::Gravity>(gz::sim::worldEntity(ecm));
    const Vector3d weight = gravity ? gravity->Data() : Vector3d(0, 0, -9.8);
    double nose = up;
    Vector3d push;
    if (l.phase == Launch::kThrown) {
      const Vector3d gone = l.last - held;
      const double along = gone.Dot(way), quick = speed.Dot(way);
      if (along >= l.length || quick >= l.speed || l.since > 3) return begin(Launch::kFlies);
      const Vector3d beside = gone - way * along, drifting = speed - way * quick;
      push = way * (l.speed * l.speed / (2 * l.length)) - beside * 200 - drifting * 28;
    } else {
      const double t = l.phase == Launch::kLifted ? Smooth(l.since / kLift) : 1;
      nose = l.from.Rot().Pitch() * -1 * (1 - t) + up * t;
      const Vector3d goal = l.from.Pos() + Vector3d(0, 0, l.height * t);
      push = (goal - l.last) * 100 - speed * 20;
      if (push.Length() > 40) push = push.Normalized() * 40;
      if (l.phase == Launch::kLifted && l.since > kLift) begin(Launch::kHeld);
      else if (l.phase == Launch::kHeld && l.since > kHold) begin(Launch::kThrown);
    }
    const Quaterniond wanted(0, -nose, l.yaw);
    Quaterniond off = wanted * base.Rot().Inverse();
    if (off.W() < 0) off = -off;
    const Vector3d turn = Vector3d(off.X(), off.Y(), off.Z()) * 2 * 225 - rate * 30;  // rad/s2
    const auto moment = centre.Rot() * (inertial->Data().MassMatrix().Moi() * centre.Rot().RotateVectorReverse(turn));
    gz::sim::Link(l.link).AddWorldWrench(ecm, (push - weight) * l.mass, moment);
  }
};

Launchers::Launchers() : impl_(std::make_unique<Impl>()) {}
Launchers::~Launchers() = default;

void Launchers::ReadScene(const EntityComponentManager &ecm) {
  std::lock_guard lock(impl_->mutex);
  std::map<std::string, Launch> found;
  ecm.Each<components::Model, components::ModelSdf, components::Name>([&](const Entity &id, const auto *, const auto *sdf, const auto *name) {
    const auto e = sdf->Data().Element() ? sdf->Data().Element()->FindElement("robosim:launch") : nullptr;
    if (!e) return true;
    if (const auto *still = ecm.Component<components::Static>(id); still && still->Data()) return true;
    if (const auto old = impl_->all.find(name->Data()); old != impl_->all.end() && old->second.model == id) {
      found.insert(*old);
      return true;
    }
    Launch l;
    l.model = id;
    l.speed = Number(e, "speed", l.speed, 0.5, 80), l.pitch = Number(e, "pitch", l.pitch, -10, 80);
    l.height = Number(e, "height", l.height, 0, 50), l.length = Number(e, "length", l.length, 0.2, 50);
    if (const auto a = e->GetAttribute("auto")) l.automatic = a->GetAsString() != "no" && a->GetAsString() != "false" && a->GetAsString() != "0";
    ecm.Each<components::Link, components::ParentEntity, components::CanonicalLink>([&](const Entity &link, const auto *, const auto *of, const auto *) {
      if (of->Data() == id) l.link = link;
      return !l.link;
    });
    if (!l.link) return true;
    std::function<void(const gz::msgs::Actuators &)> hear = [told = l.told](const gz::msgs::Actuators &m) {
      bool turns = false;
      for (const double v : m.velocity()) turns |= v > 0;
      *told = turns;
    };
    impl_->node.Subscribe("/" + name->Data() + "/command/motor_speed", hear);
    found[name->Data()] = l;
    return true;
  });
  for (const auto &[name, l] : impl_->all)
    if (!found.count(name)) impl_->node.Unsubscribe("/" + name + "/command/motor_speed");
  impl_->all = std::move(found);
}

void Launchers::PreUpdate(const gz::sim::UpdateInfo &info, EntityComponentManager &ecm) {
  const double dt = std::chrono::duration<double>(info.dt).count();
  if (info.paused || dt <= 0) return;
  std::lock_guard lock(impl_->mutex);
  for (auto &[name, l] : impl_->all)
    if (ecm.HasEntity(l.link)) impl_->Step(l, dt, ecm);
}

std::string Launchers::Tell(const std::string &said) {
  const auto words = Words(said);
  std::lock_guard lock(impl_->mutex);
  const auto line = [](const std::string &name, const Launch &l) {
    std::ostringstream out;
    out << "model=" << Quoted(name) << " state=" << kPhases[l.phase] << " speed=" << l.speed << " pitch=" << l.pitch << " height=" << l.height << " length=" << l.length << " auto=" << (l.automatic ? "yes" : "no");
    return out.str();
  };
  std::string which;
  for (const Word &w : words)
    if (w.key == "model") which = w.text;
  if (which.empty()) {
    if (!words.empty()) throw std::runtime_error("model= is missing");
    std::string out;
    for (const auto &[name, l] : impl_->all) out += (out.empty() ? "" : "\n") + line(name, l);
    return out;
  }
  const auto at = impl_->all.find(which);
  if (at == impl_->all.end()) throw std::runtime_error(which + " is not one that is thrown: its model has no <robosim:launch>");
  Launch l = at->second;
  for (const Word &w : words) {
    if (w.key == "model") continue;
    else if (w.key == "speed") l.speed = w.Number(0.5, 80);
    else if (w.key == "pitch") l.pitch = w.Number(-10, 80);
    else if (w.key == "height") l.height = w.Number(0, 50);
    else if (w.key == "length") l.length = w.Number(0.2, 50);
    else if (w.key == "auto") l.automatic = w.Yes();
    else if (w.key == "now") {
      if (l.phase != Launch::kWaits) throw std::runtime_error(which + " is on its way already");
      l.now = true;
    } else throw std::runtime_error("unknown word " + w.key);
  }
  at->second = l;
  return line(which, l);
}

}  // namespace robosim

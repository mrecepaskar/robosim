#include "motor_faults.hpp"

#include <map>
#include <mutex>
#include <sstream>
#include <vector>

#include <gz/sim/Model.hh>
#include <gz/sim/components/Model.hh>

#include "errors.hpp"
#include "motors.hpp"

namespace robosim {

struct MotorFaults::Impl {
  struct One {
    int number = 0;
    gz::sim::Entity joint = gz::sim::kNullEntity;
    std::string name;
    double turns = 0;  // rad/s, of the propeller
    double slowdown = 1;
    MotorState state;
    bool changed = false;
  };
  std::mutex mutex;
  std::map<std::string, std::vector<One>> all;  // of each model, in the order of their numbers
  int looked = 0;

  void Find(const gz::sim::EntityComponentManager &ecm) {
    using namespace gz::sim;
    std::map<std::string, std::vector<One>> found;
    ecm.Each<components::Model, components::SystemPluginInfo>([&](const Entity &id, const auto *, const auto *plugins) {
      const auto *name = ecm.Component<components::Name>(topLevelModel(id, ecm));
      if (!name) return true;
      const auto add = [&](int number, Entity joint, double slowdown) {
        const auto *own = ecm.Component<components::Name>(joint);
        One one{number, joint, own ? own->Data() : "", 0, slowdown, {}, false};
        for (const One &old : all[name->Data()])
          if (old.joint == joint) one.state = old.state;
        auto &list = found[name->Data()];
        list.insert(std::upper_bound(list.begin(), list.end(), one, [](const One &a, const One &b) { return a.number < b.number; }), one);
      };
      for (const auto &p : plugins->Data().plugins()) {
        const std::string &xml = p.innerxml();
        if (const Motor m = MotorOf(ecm, id, p); m.joint != kNullEntity) add(static_cast<int>(NumberIn(xml, "actuator_number", NumberIn(xml, "motorNumber", 0))), m.joint, m.slowdown);
        if (p.name() != "robosim::Aircraft") continue;
        for (size_t at = 0; (at = xml.find("<propeller", at)) != std::string::npos; ++at) {
          const std::string part = xml.substr(at, xml.find("</propeller", at) - at + 12);
          if (const Entity joint = Model(id).JointByName(ecm, Inside(part, "joint")); joint != kNullEntity) add(static_cast<int>(NumberIn(part, "motor_number", 0)), joint, NumberIn(part, "visual_slowdown", 10));
        }
      }
      return true;
    });
    all = found;
  }
};

MotorFaults::MotorFaults() : impl_(std::make_unique<Impl>()) {}
MotorFaults::~MotorFaults() = default;

void MotorFaults::PreUpdate(gz::sim::EntityComponentManager &ecm) {
  Impl &m = *impl_;
  std::lock_guard lock(m.mutex);
  // The systems of a model may come some steps after it.
  if (ecm.HasNewEntities() || ecm.HasEntitiesMarkedForRemoval()) m.looked = 0;
  if (m.looked < 50 && m.looked++ % 10 == 0) m.Find(ecm);
  for (auto &[name, motors] : m.all)
    for (auto &one : motors) {
      if (const auto *v = ecm.Component<gz::sim::components::JointVelocity>(one.joint); v && !v->Data().empty()) one.turns = std::fabs(v->Data()[0]) * one.slowdown;
      if (!one.changed) continue;
      one.changed = false;
      if (auto *there = ecm.Component<MotorStateComponent>(one.joint)) there->Data() = one.state;
      else ecm.CreateComponent(one.joint, MotorStateComponent(one.state));
    }
}

std::string MotorFaults::Tell(const std::string &text) {
  Impl &m = *impl_;
  std::lock_guard lock(m.mutex);
  std::string of, names;
  int which = -1;
  bool set = false;
  const auto words = Words(text);
  std::vector<std::string> list;
  for (const auto &[name, motors] : m.all) list.push_back(name), names += (names.empty() ? "" : " ") + name;
  for (const Word &w : words) {
    if (w.key == "model") of = w.text;
    else if (w.key == "motor") which = static_cast<int>(w.Number(0, 1000));
    else set = true;
  }
  if (words.empty()) return "models=\"" + names + '"';
  if (of.empty() && list.size() == 1) of = list[0];
  const int at = Meant(list, of);
  if (at < 0) throw std::runtime_error("motor: " + (of.empty() ? "model=... is missing" : "there is no " + of) + (names.empty() ? "; this world has no motors that fly" : "; there are: " + names));
  auto &motors = m.all.at(list[at]);
  std::vector<Impl::One *> meant;
  for (auto &one : motors)
    if (which < 0 || one.number == which) meant.push_back(&one);
  if (meant.empty()) throw std::runtime_error("motor: " + list[at] + " has no motor " + std::to_string(which));
  if (set) {
    MotorState next = meant[0]->state;
    for (const Word &w : words) {
      if (w.key == "model" || w.key == "motor") continue;
      if (w.key == "good") next = {};
      else if (w.key == "speed") next.speed = w.Number(0, 1.5);
      else if (w.key == "thrust") next.thrust = w.Number(0, 1.5);
      else if (w.key == "vibration") next.vibration = w.Number(0, 100);
      else throw std::runtime_error("motor: there is no " + w.key + "; there are speed thrust vibration good");
    }
    for (auto *one : meant) one->state = next, one->changed = true;
  }
  std::ostringstream out;
  out << "model=" << Quoted(list[at]) << " motors=" << motors.size();
  for (const auto *one : meant)
    out << " motor" << one->number << "=\"speed=" << one->state.speed << " thrust=" << one->state.thrust << " vibration=" << one->state.vibration << " rpm=" << std::lround(one->turns * 30 / M_PI) << " joint=" << one->name << '"';
  return out.str();
}

}  // namespace robosim

#include "battery.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <vector>

#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <gz/msgs/battery_state.pb.h>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/Model.hh>
#include <gz/transport/Node.hh>
#include <gz/transport/TopicUtils.hh>
#include <sdf/Model.hh>

#include "air.hpp"
#include "errors.hpp"
#include "messages.hpp"
#include "motors.hpp"
#include "words.hpp"

namespace robosim {

double Pack::Rest(double charge) {
  constexpr double kVolts[] = {3.27, 3.69, 3.73, 3.77, 3.80, 3.84, 3.87, 3.93, 4.02, 4.11, 4.20};  // each tenth
  const double at = std::clamp(charge, 0.0, 1.0) * 10;
  const int i = std::min(static_cast<int>(at), 9);
  double volts = kVolts[i] + (kVolts[i + 1] - kVolts[i]) * (at - i);
  if (charge < 0.05) volts -= (0.05 - std::max(charge, 0.0)) * 12;  // it falls off a cliff
  return volts;
}

double Pack::Ohms() const {
  const double each = (resistance > 0 ? resistance : 15 / std::max(capacity, 0.05)) / 1000;
  const double celsius = std::clamp(kelvin - kZeroCelsius, -30.0, 60.0);
  // Twice as much for each 20 degrees less, and more when nearly empty.
  return cells * each * std::pow(2, (25 - celsius) / 20) * (1 + 0.6 * std::exp(-charge / 0.08));
}

void Pack::Take(double watts, double seconds, double around) {
  const double rest = cells * Rest(charge) - sag_, ohms = Ohms();
  if (empty_) watts = 0;
  // V * I = P with V = rest - I * R; more than rest^2 / 4R cannot be had.
  const double root = rest * rest - 4 * ohms * watts;
  current = root > 0 ? (rest - std::sqrt(root)) / (2 * ohms) : rest / (2 * ohms);
  voltage = rest - current * ohms;
  sag_ += (current * ohms * 0.7 - sag_) * (1 - std::exp(-seconds / 25));
  charge = std::max(charge - current * seconds / 3600 / capacity, 0.0);
  // A cold pack stops early, since its voltage falls below what cells bear. It weighs 6 g for each Wh.
  // Only when it lasts: a motor that is started hard pulls the voltage down for a moment, and nothing comes of it.
  low_ = watts > 0 && voltage < (charge < 0.15 ? 2.9 : 2.5) * cells ? low_ + seconds : 0;
  if (low_ >= 1) empty_ = true;
  const double heat = 0.0065 * capacity * cells * 3.7 * 1000;  // J/K
  kelvin += (current * current * ohms * 1.7 - (kelvin - around) * 0.012 * std::pow(capacity * cells * 3.7, 0.67)) * seconds / heat;
  if (charge <= 0) empty_ = true;
}

// MAVLink's BATTERY_STATUS: PX4 takes it for a battery that measures itself, so that its warnings and its log come from this one.
class ToPx4 {
 public:
  ToPx4() : socket_(::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0)) {}
  ~ToPx4() { if (socket_ >= 0) ::close(socket_); }
  ToPx4(const ToPx4 &) = delete;
  ToPx4 &operator=(const ToPx4 &) = delete;

  /// `instance`: the number of the PX4; it listens there for its camera, and takes this as well.
  void Send(int instance, const Pack &p) {
    uint8_t b[12 + 36 + 2] = {0xFD, 36, 0, 0, number_++, static_cast<uint8_t>(instance + 1), 180, 147, 0, 0};
    uint8_t *at = b + 10;
    const auto put = [&](long value, int bytes) { for (int i = 0; i < bytes; ++i) *at++ = static_cast<uint8_t>(value >> 8 * i); };
    const int cells = std::min(p.cells > 0 ? static_cast<int>(std::lround(p.cells)) : 1, 10);  // it has room for ten; of more it gets the sum
    put(std::lround((1 - p.charge) * p.capacity * 1000), 4), put(-1, 4), put(std::lround((p.kelvin - kZeroCelsius) * 100), 2);
    for (int i = 0; i < 10; ++i) put(i < cells ? std::lround(std::clamp(p.voltage / cells * 1000, 0.0, 65534.0)) : 65535, 2);
    put(std::lround(std::min(p.current * 100, 32767.0)), 2);
    put(0, 1), put(1, 1), put(1, 1), put(p.Empty() ? 0 : std::lround(p.charge * 100), 1);
    uint16_t crc = 0xFFFF;
    const auto add = [&](uint8_t c) {
      uint8_t t = c ^ static_cast<uint8_t>(crc);
      t ^= static_cast<uint8_t>(t << 4);
      crc = static_cast<uint16_t>((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4));
    };
    for (const uint8_t *c = b + 1; c != at; ++c) add(*c);
    add(154), put(crc, 2);
    sockaddr_in to{};
    to.sin_family = AF_INET, to.sin_port = htons(static_cast<uint16_t>(14280 + instance)), to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    [[maybe_unused]] const auto sent = ::sendto(socket_, b, static_cast<size_t>(at - b), 0, reinterpret_cast<const sockaddr *>(&to), sizeof to);
  }

 private:
  int socket_;
  uint8_t number_ = 0;
};

struct Batteries::Impl {
  struct One {
    gz::sim::Entity model = gz::sim::kNullEntity;
    std::string name = "battery", of;  // its model
    Pack pack, full;
    double idle = 5, efficiency = 0.75;
    bool pushes = true;    // the motors feel the voltage
    int px4 = -1;          // the number of the PX4 that is told of it
    std::vector<Motor> motors;
    double mass = 0;
    gz::math::Vector3d place, velocity;
    bool known = false;
    double watts = 0, next = 0, owed = 0;
    gz::transport::Node::Publisher to;
  };
  std::mutex mutex;
  std::map<gz::sim::Entity, One> all;
  std::map<std::string, gz::sim::Entity> models;  // that could have one
  std::vector<std::string> wishes;                // words for models that have none yet
  gz::transport::Node node;
  ToPx4 px4;
  double last = -1;

  static void Set(One &b, const Word &w) {
    if (w.key == "name") b.name = w.text;
    else if (w.key == "cells") b.pack.cells = w.Number(1, 400);
    else if (w.key == "capacity") b.pack.capacity = w.Number(0.05, 10000);
    else if (w.key == "charge") b.pack.charge = w.Number(0, 1);
    else if (w.key == "resistance") b.pack.resistance = w.Number(0, 1000);
    else if (w.key == "temperature") b.pack.kelvin = kZeroCelsius + w.Number(-40, 80);
    else if (w.key == "idle") b.idle = w.Number(0, 1e6);
    else if (w.key == "efficiency") b.efficiency = w.Number(0.05, 1);
    else if (w.key == "push") b.pushes = w.Yes();
    else if (w.key == "px4") b.px4 = w.text == "no" ? -1 : static_cast<int>(w.Number(0, 249));
    else throw std::runtime_error("battery: there is no " + w.key);
  }
  void Begin(const gz::sim::EntityComponentManager &ecm, One &b) {
    using namespace gz::sim;
    b.motors.clear(), b.mass = 0;
    ecm.Each<components::Model, components::SystemPluginInfo>([&](const Entity &id, const auto *, const auto *plugins) {
      if (topLevelModel(id, ecm) == b.model)
        for (const auto &p : plugins->Data().plugins())
          if (const Motor m = MotorOf(ecm, id, p); m.joint != kNullEntity) b.motors.push_back(m);
      return true;
    });
    ecm.Each<components::Link, components::Inertial>([&](const Entity &id, const auto *, const auto *inertial) {
      if (topLevelModel(id, ecm) == b.model) b.mass += inertial->Data().MassMatrix().Mass();
      return true;
    });
    const std::string topic = gz::transport::TopicUtils::AsValidTopic("/model/" + b.of + "/battery/" + b.name + "/state");
    b.to = node.Advertise<gz::msgs::BatteryState>(topic);
    b.pack.Take(b.idle, 0, b.pack.kelvin);
  }
  static std::string Words(const One &b) {
    std::ostringstream out;
    const Pack &p = b.pack;
    out << "model=" << Quoted(b.of) << " name=" << Quoted(b.name) << " cells=" << p.cells << " capacity=" << p.capacity << " charge=" << std::round(p.charge * 1e4) / 1e4 << " voltage=" << std::round(p.voltage * 100) / 100
        << " current=" << std::round(p.current * 100) / 100 << " power=" << std::round(b.watts) << " temperature=" << std::round((p.kelvin - kZeroCelsius) * 10) / 10 << " empty=" << (p.Empty() ? "yes" : "no");
    if (p.current > 0.01) out << " minutes=" << std::round(p.charge * p.capacity / p.current * 600) / 10;
    return out.str();
  }
};

Batteries::Batteries() : impl_(std::make_unique<Impl>()) {}
Batteries::~Batteries() = default;

void Batteries::PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) {
  using namespace gz::sim;
  Impl &m = *impl_;
  std::lock_guard lock(m.mutex);
  if (ecm.HasNewEntities() || ecm.HasEntitiesMarkedForRemoval() || m.last < 0) {
    m.models.clear();
    const Entity world = worldEntity(ecm);
    for (auto it = m.all.begin(); it != m.all.end();) it = ecm.HasEntity(it->first) ? std::next(it) : m.all.erase(it);
    ecm.Each<components::Model, components::Name, components::ParentEntity, components::ModelSdf>([&](const Entity &id, const auto *, const auto *name, const auto *parent, const auto *sdf) {
      const Entity top = topLevelModel(id, ecm);
      if (parent->Data() == world) m.models[name->Data()] = id;
      const auto e = sdf->Data().Element();
      if (!e || !e->HasElement("robosim:battery") || m.all.count(top)) return true;
      Impl::One b;
      b.model = top;
      const auto *own = ecm.Component<components::Name>(top);
      b.of = own ? own->Data() : name->Data();
      b.pack.kelvin = ClimateOf(ecm).Kelvin(0);
      try {
        const auto s = e->FindElement("robosim:battery");
        for (size_t i = 0; i < s->GetAttributeCount(); ++i) Impl::Set(b, {s->GetAttribute(static_cast<unsigned>(i))->GetKey(), s->GetAttribute(static_cast<unsigned>(i))->GetAsString()});
        b.full = b.pack;
        m.Begin(ecm, m.all[top] = b);
      } catch (const std::exception &error) {
        std::fprintf(stderr, "[robosim] %s: %s\n", b.of.c_str(), error.what());
      }
      return true;
    });
  }
  for (const auto &words : m.wishes) {
    Impl::One b;
    for (const Word &w : Words(words))
      if (w.key == "model") b.of = w.text;
    const auto at = m.models.find(b.of);
    if (at == m.models.end() || m.all.count(at->second)) continue;
    b.model = at->second, b.pack.kelvin = ClimateOf(ecm).Kelvin(0);
    for (const Word &w : Words(words))
      if (w.key != "model") Impl::Set(b, w);
    b.full = b.pack;
    m.Begin(ecm, m.all[at->second] = b);
  }
  m.wishes.clear();
  const double now = std::chrono::duration<double>(info.simTime).count();
  if (now < m.last)
    for (auto &[id, b] : m.all) b.pack = b.full, b.next = 0, b.known = false;
  m.last = now;
  if (info.paused) return;
  const double step = std::chrono::duration<double>(info.dt).count();
  for (auto &[id, b] : m.all) {
    b.owed += step;
    if (b.owed < 0.0099) continue;
    const double passed = b.owed;
    b.owed = 0;
    double watts = b.idle, most = b.idle + 1e-6;
    for (const Motor &motor : b.motors) watts += motor.Power(motor.Speed(ecm)) / b.efficiency, most += motor.Power(motor.fastest) / b.efficiency;
    const auto place = worldPose(id, ecm).Pos();
    if (const auto *drain = ecm.Component<DrainComponent>(id)) {
      watts += drain->Data().watts, most += drain->Data().most;
    } else if (b.motors.empty() && b.known) {
      // Wheels: rolling, climbing and speeding up.
      const auto velocity = (place - b.place) / passed;
      if (velocity.Length() < 100) {
        const double speed = velocity.Length(), faster = (speed - b.velocity.Length()) / passed;
        const double pull = b.mass * (0.03 * 9.81 * (speed > 0.01) + std::clamp(faster, 0.0, 10.0) + 9.81 * std::max(velocity.Z() / std::max(speed, 0.01), 0.0));
        watts += pull * speed / b.efficiency, most += b.mass * 20;
        b.velocity = velocity;
      }
    }
    b.place = place, b.known = true;
    b.watts += (watts - b.watts) * std::min(passed / 0.05, 1.0);
    b.pack.Take(b.watts, passed, ClimateOf(ecm).Kelvin(place.Z()));
    Supply supply;
    supply.load = std::min(b.watts / most, 1.0);
    // The numbers of a motor model are taken as those for half full cells.
    if (b.pack.Empty()) supply.push = 0;
    else if (b.pushes) supply.push = std::clamp(b.pack.voltage / (b.pack.cells * 3.8), 0.3, 1.2);
    if (auto *there = ecm.Component<SupplyComponent>(id)) there->Data() = supply;
    else ecm.CreateComponent(id, SupplyComponent(supply));
    if (now < b.next) continue;
    b.next = now + 0.1;
    if (b.px4 >= 0) m.px4.Send(b.px4, b.pack);
    if (!b.to.HasConnections()) continue;
    gz::msgs::BatteryState out;
    SetTime(out.mutable_header(), std::llround(now * 1e9));
    out.set_voltage(b.pack.voltage), out.set_current(b.pack.current), out.set_charge(b.pack.charge * b.pack.capacity), out.set_capacity(b.pack.capacity);
    out.set_percentage(b.pack.charge * 100);
    out.set_power_supply_status(gz::msgs::BatteryState::DISCHARGING);
    b.to.Publish(out);
  }
}

std::string Batteries::Tell(const std::string &words) {
  Impl &m = *impl_;
  std::lock_guard lock(m.mutex);
  std::string of;
  const auto all = Words(words);
  for (const Word &w : all)
    if (w.key == "model") of = w.text;
  std::string answer;
  if (of.empty()) {
    if (!all.empty()) throw std::runtime_error("battery: model=... is missing");
    for (const auto &[id, b] : m.all) answer += (answer.empty() ? "" : " ") + b.of;
    return "models=\"" + answer + '"';
  }
  const auto model = m.models.find(of);
  if (model == m.models.end()) throw std::runtime_error("battery: there is no model " + of);
  const auto at = m.all.find(model->second);
  Impl::One next = at == m.all.end() ? Impl::One{} : at->second;
  bool set = false, filled = false;
  for (const Word &w : all)
    if (w.key != "model") {
      if (w.key == "name" && at != m.all.end()) throw std::runtime_error("battery: the name stays as it is");
      Impl::Set(next, w), set = true, filled |= w.key == "charge";
    }
  if (at == m.all.end()) {
    if (!set) throw std::runtime_error("battery: " + of + " has none; give it one with cells=4 capacity=5");
    m.wishes.push_back(words);
    return words;
  }
  if (set) {
    if (filled) {  // another pack: rested
      const Pack old = next.pack;
      next.pack = Pack{};
      next.pack.cells = old.cells, next.pack.capacity = old.capacity, next.pack.charge = old.charge, next.pack.resistance = old.resistance, next.pack.kelvin = old.kelvin;
      next.pack.Take(std::max(next.watts, next.idle), 0, next.pack.kelvin);
    }
    next.full = next.pack, at->second = next;
  }
  return Impl::Words(at->second);
}

}  // namespace robosim

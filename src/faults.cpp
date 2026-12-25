#include "faults.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>

#include <gz/sim/Util.hh>
#include <gz/sim/components/AirPressureSensor.hh>
#include <gz/sim/components/AirSpeedSensor.hh>
#include <gz/sim/components/Imu.hh>
#include <gz/sim/components/Magnetometer.hh>
#include <gz/sim/components/NavSat.hh>
#include <gz/sim/components/SphericalCoordinates.hh>

namespace robosim {
namespace {
double Dot(const Vec3 &a, const Vec3 &b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

const std::map<std::string, std::set<std::string>> kKnown{
    {"imu", {"dead", "accel_bias", "gyro_bias", "accel_scale", "gyro_scale", "misalignment", "accel_range", "gyro_range", "accel_drift", "gyro_drift", "warms"}},
    {"navsat", {"dead", "stuck", "accuracy", "satellites", "jamming", "spoof", "delay"}},
    {"air_pressure", {"dead", "stuck", "bias", "drift", "wander", "airspeed"}},
    {"air_speed", {"dead", "stuck", "bias", "scale", "blocked", "ice", "heater"}},
    {"magnetometer", {"dead", "iron", "soft", "motors"}}};

std::vector<double> Numbers(const Word &word) {
  if (word.text.empty() || word.text == "yes" || word.text == "true" || word.text == "on") return {1};
  if (word.text == "no" || word.text == "false" || word.text == "off") return {0};
  std::vector<double> out;
  std::string text = word.text;
  std::replace(text.begin(), text.end(), ',', ' ');
  std::istringstream in(text);
  for (std::string one; in >> one;) out.push_back(Word{word.key, one}.Number());
  if (out.size() != 1 && out.size() != 3) throw std::runtime_error("sensor: " + word.key + " is one number or three, such as 1,0,0");
  return out;
}

void Set(SensorErrors &errors, const std::string &type, const Word &word) {
  const auto &known = kKnown.at(type);
  if (!known.count(word.key)) {
    std::string all;
    for (const auto &k : known) all += " " + k;
    throw std::runtime_error("sensor: " + type + " has no " + word.key + "; it has" + all);
  }
  const auto values = Numbers(word);
  if (std::all_of(values.begin(), values.end(), [](double v) { return v == 0; })) errors.values.erase(word.key);
  else errors.values[word.key] = values;
}
}  // namespace

std::vector<Satellite> SatellitesOver(double latitude, double longitude, double seconds) {
  constexpr double kEarth = 6371, kTurns = 7.2921159e-5, kPull = 398600.4;  // km, rad/s, km3/s2
  const double la = latitude * M_PI / 180, lo = longitude * M_PI / 180;
  const Vec3 up{std::cos(la) * std::cos(lo), std::cos(la) * std::sin(lo), std::sin(la)};
  const Vec3 east{-std::sin(lo), std::cos(lo), 0}, north{-std::sin(la) * std::cos(lo), -std::sin(la) * std::sin(lo), std::cos(la)};
  std::vector<Satellite> out;
  struct Kind {
    int planes, each;
    double radius, tilt, shift;
  };
  for (const Kind &k : {Kind{6, 5, 26560, 55, 0.35}, Kind{3, 8, 29600, 56, 0.9}}) {
    const double speed = std::sqrt(kPull / std::pow(k.radius, 3)), tilt = k.tilt * M_PI / 180;
    for (int p = 0; p < k.planes; ++p)
      for (int i = 0; i < k.each; ++i) {
        const double node = 2 * M_PI * p / k.planes + k.shift - kTurns * seconds, at = 2 * M_PI * (i + 0.37 * p) / k.each + speed * seconds;
        const Vec3 place{k.radius * (std::cos(node) * std::cos(at) - std::sin(node) * std::sin(at) * std::cos(tilt)),
                         k.radius * (std::sin(node) * std::cos(at) + std::cos(node) * std::sin(at) * std::cos(tilt)), k.radius * std::sin(at) * std::sin(tilt)};
        const Vec3 to{place[0] - kEarth * up[0], place[1] - kEarth * up[1], place[2] - kEarth * up[2]};
        const double far = std::sqrt(Dot(to, to));
        const Vec3 way{Dot(to, east) / far, Dot(to, north) / far, Dot(to, up) / far};
        if (way[2] > 0) out.push_back({way, std::asin(way[2])});
      }
  }
  return out;
}

Reception ReceiveAt(double latitude, double longitude, double seconds, double jamming, const std::function<Sight(const Vec3 &)> &look) {
  Reception out;
  double normal[4][8] = {};
  for (const Satellite &s : SatellitesOver(latitude, longitude, seconds)) {
    if (s.rise < 7 * M_PI / 180) continue;
    const Sight sight = look(s.way);
    if (sight == Sight::kBlocked) {
      ++out.hidden;
      continue;
    }
    // Carrier to noise, dB Hz.
    const double strength = 37 + 12 * s.way[2] - (sight == Sight::kLeaves ? 9 : 0) - jamming;
    if (strength < 27) continue;
    ++out.satellites;
    const double row[4] = {s.way[0], s.way[1], s.way[2], 1};
    for (int i = 0; i < 4; ++i)
      for (int j = 0; j < 4; ++j) normal[i][j] += row[i] * row[j];
  }
  out.hdop = out.vdop = 99;
  // Signals that come over a wall instead of straight.
  out.echoes = 1.2 * std::sqrt(static_cast<double>(out.hidden)) * (out.satellites < 8 ? 1.5 : 1);
  if (out.satellites < 4) return out;
  for (int i = 0; i < 4; ++i) normal[i][4 + i] = 1;
  for (int c = 0; c < 4; ++c) {
    int best = c;
    for (int r = c + 1; r < 4; ++r)
      if (std::fabs(normal[r][c]) > std::fabs(normal[best][c])) best = r;
    if (std::fabs(normal[best][c]) < 1e-6) {
      out.satellites = 3;  // all in one line
      return out;
    }
    std::swap(normal[c], normal[best]);
    for (int r = 0; r < 4; ++r) {
      if (r == c) continue;
      const double times = normal[r][c] / normal[c][c];
      for (int k = 0; k < 8; ++k) normal[r][k] -= times * normal[c][k];
    }
  }
  out.hdop = std::sqrt(normal[0][4] / normal[0][0] + normal[1][5] / normal[1][1]), out.vdop = std::sqrt(normal[2][6] / normal[2][2]);
  return out;
}

struct Faults::Impl {
  Look look;
  struct One {
    gz::sim::Entity id;
    std::string name, type;
    SensorErrors errors, own;  // now, and as its model says
    bool changed = true;
    double looked = -1;
    Reception sky;
  };
  std::mutex mutex;
  std::vector<One> all;
  double last = -1;
};

Faults::Faults(Look look) : impl_(std::make_unique<Impl>()) { impl_->look = std::move(look); }
Faults::~Faults() = default;

void Faults::PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) {
  using namespace gz::sim;
  Impl &m = *impl_;
  std::lock_guard lock(m.mutex);
  if (ecm.HasNewEntities() || ecm.HasEntitiesMarkedForRemoval() || m.last < 0) {
    const auto old = std::move(m.all);
    m.all.clear();
    const auto add = [&](const char *type, const Entity &id, const sdf::Sensor &sensor) {
      for (const auto &o : old)
        if (o.id == id) return m.all.push_back(o);
      Impl::One one;
      const std::string scope = scopedName(id, ecm, "/");
      const size_t at = scope.find("model/"), from = at == std::string::npos ? 0 : at + 6;
      one.id = id, one.type = type, one.name = scope.substr(from, scope.find('/', from) - from) + '/' + sensor.Name();
      if (const auto e = sensor.Element(); e && e->HasElement("robosim:errors")) try {
          const auto s = e->FindElement("robosim:errors");
          for (size_t i = 0; i < s->GetAttributeCount(); ++i) Set(one.errors, type, {s->GetAttribute(static_cast<unsigned>(i))->GetKey(), s->GetAttribute(static_cast<unsigned>(i))->GetAsString()});
        } catch (const std::exception &error) {
          std::fprintf(stderr, "[robosim] %s: %s\n", one.name.c_str(), error.what());
        }
      one.own = one.errors;
      m.all.push_back(one);
    };
    ecm.Each<components::Imu>([&](const Entity &id, const auto *s) { return add("imu", id, s->Data()), true; });
    ecm.Each<components::NavSat>([&](const Entity &id, const auto *s) { return add("navsat", id, s->Data()), true; });
    ecm.Each<components::AirPressureSensor>([&](const Entity &id, const auto *s) { return add("air_pressure", id, s->Data()), true; });
    ecm.Each<components::AirSpeedSensor>([&](const Entity &id, const auto *s) { return add("air_speed", id, s->Data()), true; });
    ecm.Each<components::Magnetometer>([&](const Entity &id, const auto *s) { return add("magnetometer", id, s->Data()), true; });
  }
  const double now = std::chrono::duration<double>(info.simTime).count();
  if (now < m.last)
    for (auto &one : m.all) one.looked = -1;
  m.last = now;
  for (auto &one : m.all) {
    if (one.changed) {
      one.changed = false;
      if (auto *there = ecm.Component<SensorErrorsComponent>(one.id)) there->Data() = one.errors;
      else if (one.errors.Any()) ecm.CreateComponent(one.id, SensorErrorsComponent(one.errors));
    }
    if (one.type != "navsat" || one.errors.Of("satellites") <= 0 || (one.looked >= 0 && now - one.looked < 0.5)) continue;
    const auto *earth = ecm.Component<components::SphericalCoordinates>(worldEntity(ecm));
    if (!earth) continue;
    one.looked = now;
    const auto place = worldPose(one.id, ecm).Pos();
    // SphericalFromLocalPosition() mixes up the signs, for the sake of old worlds.
    const auto on_earth = earth->Data().PositionTransform(place, gz::math::SphericalCoordinates::LOCAL2, gz::math::SphericalCoordinates::SPHERICAL);
    const double turn = earth->Data().HeadingOffset().Radian(), c = std::cos(turn), n = std::sin(turn);
    // The antenna looks past its own vehicle. The day begins somewhere in the orbits.
    one.sky = ReceiveAt(on_earth.X() * 180 / M_PI, on_earth.Y() * 180 / M_PI, 43200 + now, one.errors.Of("jamming"), [&](const Vec3 &way) {
      return m.look({place.X(), place.Y(), place.Z() + 0.3}, {c * way[0] + n * way[1], -n * way[0] + c * way[1], way[2]});
    });
    if (auto *there = ecm.Component<ReceptionComponent>(one.id)) there->Data() = one.sky;
    else ecm.CreateComponent(one.id, ReceptionComponent(one.sky));
  }
}

std::string Faults::Tell(const std::string &text) {
  Impl &m = *impl_;
  std::lock_guard lock(m.mutex);
  auto words = Words(text);
  std::string name, names;
  for (auto it = words.begin(); it != words.end();)
    if (it->key == "sensor") name = it->text, it = words.erase(it);
    else ++it;
  std::vector<std::string> list;
  for (const auto &one : m.all) names += (names.empty() ? "" : " ") + one.name, list.push_back(one.name);
  const int at = Meant(list, name);
  Impl::One *found = at < 0 ? nullptr : &m.all[at];
  if (name.empty() && words.empty()) return "sensors=\"" + names + '"';
  if (!found) throw std::runtime_error("sensor: there is no " + name + (names.empty() ? "; this world has none that can fail" : "; there are: " + names));
  SensorErrors next = found->errors;
  for (const Word &w : words) {
    if (w.key == "clear") next = {};
    else if (w.key == "reset") next = found->own;
    else Set(next, found->type, w);
  }
  if (!words.empty()) found->errors = next, found->changed = true, found->looked = -1;
  std::ostringstream out;
  out << "sensor=" << Quoted(found->name) << " type=" << found->type;
  for (const auto &[key, values] : next.values) {
    out << ' ' << key << '=';
    for (size_t i = 0; i < values.size(); ++i) out << (i ? "," : "") << values[i];
  }
  out << " can=\"";
  const auto &can = kKnown.at(found->type);
  for (auto it = can.begin(); it != can.end(); ++it) out << (it == can.begin() ? "" : " ") << *it;
  out << '"';
  if (found->type == "navsat" && found->looked >= 0) out << " seen=" << found->sky.satellites << " hidden=" << found->sky.hidden << " hdop=" << found->sky.hdop;
  return out.str();
}

}  // namespace robosim

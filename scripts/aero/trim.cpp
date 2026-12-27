// What an aeroplane of robosim::Aircraft does in steady flight, out of its model: the angle, elevator and throttle for each speed, how slow, fast and
// steep it can go, where its neutral point is, and what its controls do. scripts/assets/planes.py sets the centre of gravity and PX4 by it.
// usage: trim MODEL.sdf MASS SPEED JOINT:LIMIT:ROLL:PITCH:YAW...   (LIMIT in rad at full command; ROLL, PITCH, YAW from -1 to 1 as in PX4's CA_SV_CSn_TRQ)
#include <cstdio>
#include <iostream>
#include <sstream>

#include <sdf/parser.hh>
#include <sdf/SDFImpl.hh>

#include "../../src/flight/airframe_sdf.hpp"

using namespace robosim::flight;

struct Stick {
  std::string joint;
  double limit, roll, pitch, yaw;
};
static std::vector<Stick> sticks;
static Airframe plane;
static double weight;
static constexpr double h = 0.02;

static Wrench Steady(double speed, double alpha, double pitch, double throttle, double roll = 0, double yaw = 0, Vector3d turning = Vector3d::Zero, double beta = 0, int rounds = 16) {
  for (Surface &s : plane.surfaces)
    for (Control &c : s.controls)
      for (const Stick &k : sticks)
        if (k.joint == c.joint) c.angle = k.limit * std::clamp((k.roll * roll + k.pitch * pitch + k.yaw * yaw) * 2, -1.0, 1.0);
  for (Engine &e : plane.engines) e.throttle = throttle;
  Motion air;
  air.through = Vector3d(speed * std::cos(alpha) * std::cos(beta), speed * std::sin(beta), -speed * std::sin(alpha) * std::cos(beta));
  air.turning = turning;
  Wrench w;
  for (int i = 0; i < rounds; ++i) w = plane.Step(air, 0.03);
  return w;
}

struct Trim {
  double alpha = 0.05, pitch = 0, throttle = 0.4;
  bool good = false;
};

/// Level flight; when `throttle` is given, the plane may go up or down with it, and `climb` tells how fast.
static Trim Level(double speed, Trim t, double fixed = -1, double *climb = nullptr) {
  t.good = false;
  if (fixed >= 0) t.throttle = fixed;
  const auto rest = [&](const Trim &q, double r[3], int rounds) {
    const Wrench w = Steady(speed, q.alpha, q.pitch, q.throttle, 0, 0, Vector3d::Zero, 0, rounds);
    const double c = std::cos(q.alpha), s = std::sin(q.alpha);
    r[0] = (w.force.Z() * c + w.force.X() * s) / weight - 1;  // up
    r[1] = w.torque.Y() / (weight * plane.Chord());
    r[2] = (w.force.X() * c - w.force.Z() * s) / weight;      // forwards
  };
  double r[3];
  for (int n = 0; n < 40; ++n) {
    rest(t, r, 16);
    if (std::fabs(r[0]) + std::fabs(r[1]) + (fixed >= 0 ? 0 : std::fabs(r[2])) < 2e-3) {
      t.good = std::fabs(t.pitch) < 1 && t.throttle <= 1 && plane.report.stalled < 0.5;
      break;
    }
    double a[3][3], q[3];
    Trim moved[3] = {t, t, t};
    moved[0].alpha += 0.004, moved[1].pitch += 0.02, moved[2].throttle += 0.02;
    const double step[3] = {0.004, 0.02, 0.02};
    const int size = fixed >= 0 ? 2 : 3;
    for (int k = 0; k < size; ++k) {
      rest(moved[k], q, 12);
      for (int i = 0; i < 3; ++i) a[i][k] = (q[i] - r[i]) / step[k];
    }
    if (size == 2) a[0][2] = a[1][2] = a[2][0] = a[2][1] = 0, a[2][2] = 1, r[2] = 0;
    const gz::math::Matrix3d m(a[0][0], a[0][1], a[0][2], a[1][0], a[1][1], a[1][2], a[2][0], a[2][1], a[2][2]);
    if (std::fabs(m.Determinant()) < 1e-12) break;
    const Vector3d d = m.Inverse() * Vector3d(r[0], r[1], r[2]);
    t.alpha -= std::clamp(d.X(), -0.04, 0.04), t.pitch = std::clamp(t.pitch - std::clamp(d.Y(), -0.25, 0.25), -1.6, 1.6);
    if (size == 3) t.throttle = std::clamp(t.throttle - std::clamp(d.Z(), -0.15, 0.15), 0.0, 1.3);
    if (std::fabs(t.alpha) > 0.5) break;
  }
  if (climb) rest(t, r, 30), *climb = r[2] * speed;
  return t;
}

int main(int count, char **words) {
  if (count < 4) return 2;
  sdf::SDFPtr file(new sdf::SDF());
  sdf::init(file);
  sdf::Errors errors;
  if (!sdf::readFile(words[1], file, errors)) return std::cerr << "cannot read " << words[1] << "\n", 1;
  sdf::ElementPtr plugin;
  for (auto p = file->Root()->GetElement("model")->FindElement("plugin"); p; p = p->GetNextElement("plugin"))
    if (p->Get<std::string>("name") == "robosim::Aircraft") plugin = p;
  if (!plugin) return std::cerr << "no robosim::Aircraft in it\n", 1;
  plane = ReadAirframe(plugin);
  plane.strength = 0;  // the fastest speed must not break the wing for what is asked afterwards
  weight = std::atof(words[2]) * 9.80665;
  const double cruise = std::atof(words[3]);
  for (int i = 4; i < count; ++i) {
    std::istringstream in(words[i]);
    Stick s;
    std::string part;
    std::getline(in, s.joint, ':');
    for (double *v : {&s.limit, &s.roll, &s.pitch, &s.yaw}) std::getline(in, part, ':'), *v = std::atof(part.c_str());
    sticks.push_back(s);
  }
  const Trim t = Level(cruise, {});
  double up = 0, down = 0;
  const Trim full = Level(cruise, t, 1, &up);
  (void)full;
  Level(cruise, t, 0, &down);
  double slow = cruise, fast = cruise;
  Trim last = t;
  for (double v = cruise; v > cruise * 0.3; v *= 0.96) {
    last = Level(v, last, last.throttle);  // the power does not matter here
    if (!last.good) break;
    slow = v;
  }
  last = t;
  for (double v = cruise; v < cruise * 5; v *= 1.06) {
    const Trim next = Level(v, last);
    if (std::getenv("TRIM_TELL")) std::fprintf(stderr, "%.1f m/s: %d alpha %.4f pitch %.3f throttle %.3f stalled %.2f\n", v, next.good, next.alpha, next.pitch, next.throttle, plane.report.stalled);
    if (next.good) last = next, fast = v;
    else if (next.throttle >= 1 || v > fast * 1.2) break;
  }
  const Wrench now = Steady(cruise, t.alpha, t.pitch, t.throttle, 0, 0, Vector3d::Zero, 0, 80);
  const double power = plane.report.current, thrust = plane.report.thrust;

  const double turn = 0.2;
  const auto change = [&](const Wrench &w, double step = h) { return std::pair((w.force - now.force) / step, (w.torque - now.torque) / step); };
  const auto [fa, ma] = change(Steady(cruise, t.alpha + h, t.pitch, t.throttle, 0, 0, Vector3d::Zero, 0, 30));
  const auto [fp, mp] = change(Steady(cruise, t.alpha, t.pitch + h, t.throttle, 0, 0, Vector3d::Zero, 0, 30));
  const auto [fr, mr] = change(Steady(cruise, t.alpha, t.pitch, t.throttle, h, 0, Vector3d::Zero, 0, 30));
  const auto [fy, my] = change(Steady(cruise, t.alpha, t.pitch, t.throttle, 0, h, Vector3d::Zero, 0, 30));
  const auto [f1, m1] = change(Steady(cruise, t.alpha, t.pitch, t.throttle, 0, 0, {turn, 0, 0}, 0, 30), turn);
  const auto [f2, m2] = change(Steady(cruise, t.alpha, t.pitch, t.throttle, 0, 0, {0, turn, 0}, 0, 30), turn);
  const auto [f3, m3] = change(Steady(cruise, t.alpha, t.pitch, t.throttle, 0, 0, {0, 0, turn}, 0, 30), turn);
  const auto [fb, mb] = change(Steady(cruise, t.alpha, t.pitch, t.throttle, 0, 0, Vector3d::Zero, h, 30));
  (void)f1, (void)f3, (void)fr, (void)fy;
  // Signs as in PX4: roll to the right, nose up, nose to the right.
  std::printf("{\"good\": %s, \"alpha\": %.4f, \"pitch\": %.4f, \"throttle\": %.4f, \"current\": %.2f, \"thrust\": %.2f, \"stall\": %.2f, \"fastest\": %.2f, \"climb\": %.2f, \"sink\": %.2f, "
              "\"area\": %.4f, \"chord\": %.4f, \"span\": %.4f, \"neutral\": %.4f, \"lift_alpha\": %.3f, \"lift_pitch\": %.3f, \"pitch_alpha\": %.4f, \"pitch_control\": %.4f, \"pitch_rate\": %.4f, "
              "\"roll_control\": %.4f, \"roll_rate\": %.4f, \"yaw_control\": %.4f, \"yaw_rate\": %.4f, \"yaw_beta\": %.4f, \"roll_beta\": %.4f, \"lift_rate\": %.3f}\n",
              t.good ? "true" : "false", t.alpha, t.pitch, t.throttle, power, thrust, slow, fast, up, -down, plane.Area(), plane.Chord(), plane.Span(), -ma.Y() / fa.Z(), fa.Z(), fp.Z(), -ma.Y(), -mp.Y(), m2.Y(),
              mr.X(), m1.X(), -my.Z(), m3.Z(), -mb.Z(), mb.X(), -f2.Z());
}

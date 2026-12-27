// Flies aeroplanes by the forces of airframe.hpp alone: a plain wing against theory, and the Talon through what an aeroplane does: gliding,
// climbing, its highest speed, stalling, spinning, rolling, a loop, and flying low over the ground. usage: airframe_test MODEL.sdf [report]
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <gz/math/Matrix3.hh>
#include <sdf/Joint.hh>
#include <sdf/Link.hh>
#include <sdf/Model.hh>
#include <sdf/Root.hh>

#include "../src/flight/airframe_sdf.hpp"

using namespace robosim::flight;
using gz::math::Quaterniond;
static bool failed = false;
#define CHECK(ok) do { if (!(ok)) { std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #ok); failed = true; } } while (0)
constexpr double kDeg = kPi / 180, kG = 9.80665;

struct Plane {
  Airframe air;
  double mass = 0, density = 1.225, height = 1e9;
  gz::math::Matrix3d inertia, inverse;
  Vector3d centre, place, velocity, turning;  // of the centre of mass; the place and velocity in the world, the turning in the body
  Quaterniond way = Quaterniond::Identity;
  double stick[4] = {0, 0, 0, 0};  // wanted angles of servo_0 to 3
  double held = 0.2, quick = 9;    // Nm and rad/s of a servo
  double pull = 0;                 // N forwards, besides
  Vector3d force;

  explicit Plane(const char *file) {
    sdf::Root root;
    // The meshes are not needed here.
    for (const auto &e : root.Load(file)) if (!root.Model()) std::fprintf(stderr, "%s\n", e.Message().c_str());
    const auto *model = root.Model();
    if (!model) std::exit(2);
    for (sdf::ElementPtr e = model->Element()->FindElement("plugin"); e; e = e->GetNextElement("plugin"))
      if (e->Get<std::string>("name") == "robosim::Aircraft") air = ReadAirframe(e->Clone());
    const auto base = model->LinkByName("base_link")->RawPose();
    std::vector<gz::math::Inertiald> parts;
    for (uint64_t i = 0; i < model->LinkCount(); ++i) {
      const auto *link = model->LinkByIndex(i);
      gz::math::Inertiald one = link->Inertial();
      one.SetPose(base.Inverse() * link->RawPose() * one.Pose());
      parts.push_back(one), mass += one.MassMatrix().Mass(), centre += one.Pose().Pos() * one.MassMatrix().Mass();
    }
    centre /= mass;
    for (const auto &one : parts) {
      const Vector3d d = one.Pose().Pos() - centre;
      const double m = one.MassMatrix().Mass();
      inertia = inertia + one.Moi() + gz::math::Matrix3d(d.Y() * d.Y() + d.Z() * d.Z(), -d.X() * d.Y(), -d.X() * d.Z(), -d.X() * d.Y(), d.X() * d.X() + d.Z() * d.Z(), -d.Y() * d.Z(),
                                                -d.X() * d.Z(), -d.Y() * d.Z(), d.X() * d.X() + d.Y() * d.Y()) * m;
    }
    inverse = inertia.Inverse();
    air.mass = mass;
  }

  void Throttle(double t) { for (Engine &g : air.engines) g.throttle = t; }
  /// roll right, pitch up, yaw right: trailing edges in rad; the angle of a servo is positive with the edge up.
  void Stick(double roll, double pitch, double yaw) {
    const auto keep = [](double v) { return std::clamp(v, -0.49, 0.49); };
    stick[0] = keep(-roll), stick[1] = keep(roll), stick[2] = keep(pitch + yaw), stick[3] = keep(pitch - yaw);
  }
  void Start(double speed, double alpha, double throttle) {
    place = Vector3d::Zero, turning = Vector3d::Zero, way = Quaterniond(0, -alpha, 0), velocity = {speed, 0, 0};
    Throttle(throttle);
    for (Engine &g : air.engines) g.motor.speed = throttle * g.motor.battery * g.motor.kv * kPi / 30 * 0.8;
  }
  void Step(double dt) {
    Motion m;
    m.density = density, m.up = way.RotateVectorReverse(Vector3d::UnitZ), m.height = height;
    m.turning = turning, m.through = way.RotateVectorReverse(velocity) - turning.Cross(centre);
    double load[4] = {0, 0, 0, 0};
    for (Surface &s : air.surfaces)
      for (Control &c : s.controls) load[c.joint.back() - '0'] += c.torque;
    for (Surface &s : air.surfaces)
      for (Control &c : s.controls) c.angle = angle_[c.joint.back() - '0'];
    for (int i = 0; i < 4; ++i) {
      const double way_to = std::clamp(stick[i] - angle_[i], -quick * dt, quick * dt);
      // A servo that has to push harder than it can gives way.
      if (std::fabs(load[i]) > held) angle_[i] += std::copysign(std::min(quick * dt, (std::fabs(load[i]) - held) * 2 * dt / 0.01), load[i]);
      else if (load[i] * way_to < 0) angle_[i] += way_to * (1 - std::fabs(load[i]) / held);
      else angle_[i] += way_to;
    }
    Wrench w = air.Step(m, dt);
    w.force.X() += pull, w.torque += centre.Cross(Vector3d(pull, 0, 0));
    force = w.force;
    const Vector3d torque = w.torque - centre.Cross(w.force);
    velocity += (way.RotateVector(w.force) / mass - Vector3d(0, 0, kG)) * dt;
    turning += inverse * (torque - turning.Cross(inertia * turning)) * dt;
    place += velocity * dt, height += velocity.Z() * dt;
    const double a = turning.Length() * dt;
    if (a > 0) way = way * Quaterniond(turning.Normalized(), a), way.Normalize();
  }
  double Speed() const { return velocity.Length(); }
  double Alpha() const { const Vector3d v = way.RotateVectorReverse(velocity); return std::atan2(-v.Z(), v.X()); }
  double Bank() const { return way.Roll(); }          // right wing down is positive
  double Nose() const { return -way.Pitch(); }        // up is positive

  /// Holds the bank and a pitch angle, as an autopilot does.
  void Fly(double bank, double nose, double dt) {
    double off = bank - Bank();
    if (off > kPi) off -= 2 * kPi;
    if (off < -kPi) off += 2 * kPi;
    sum_ = std::clamp(sum_ + (nose - Nose()) * dt, -0.6, 0.6);
    const double slip = std::asin(std::clamp(way.RotateVectorReverse(velocity).Y() / std::max(Speed(), 1.0), -1.0, 1.0));
    const double gain = std::pow(14 / std::clamp(Speed(), 8.0, 45.0), 2);
    Stick(gain * (0.5 * off - 0.12 * turning.X()), gain * (1.0 * (nose - Nose()) + 0.8 * sum_ + 0.20 * turning.Y()), gain * (0.2 * -slip + 0.08 * turning.Z()));
    Step(dt);
  }
  double sum_ = 0;
  double angle_[4] = {0, 0, 0, 0};
};

static Airframe Wing(double span, double chord, int strips) {
  Airframe a;
  Surface s;
  s.span = span, s.root = s.tip = chord, s.strips = strips, s.main = true;
  s.profile.slope = 2 * kPi, s.profile.zero_lift = 0, s.profile.highest = 5, s.profile.lowest = -5, s.profile.drag = 0, s.profile.lift_drag = 0, s.profile.lost_drag = 0, s.profile.moment = 0, s.profile.ratio = span / chord;
  a.surfaces.push_back(s);
  a.Ready();
  return a;
}
/// Lift and drag coefficient once the wake has come to rest.
static std::pair<double, double> Steady(Airframe &a, double alpha, double height = 1e9, double roll = 0) {
  Motion m;
  const double v = 15;
  m.through = Vector3d(v * std::cos(alpha), 0, -v * std::sin(alpha)), m.up = Vector3d(std::sin(alpha), 0, std::cos(alpha)), m.height = height, m.turning = {roll, 0, 0};
  Wrench w;
  for (int i = 0; i < 1500; ++i) w = a.Step(m, 0.004);
  const double q = 0.5 * m.density * v * v * a.Area();
  if (roll != 0) return {w.torque.X() / (q * a.Span()), 0};
  return {(w.force.Z() * std::cos(alpha) + w.force.X() * std::sin(alpha)) / q, -(w.force.X() * std::cos(alpha) - w.force.Z() * std::sin(alpha)) / q};
}

int main(int count, char **args) {
  // A rectangular wing six times as long as wide, against H. Glauert, "The Elements of Aerofoil and Airscrew Theory": tau 0.163, delta 0.046.
  {
    Airframe a = Wing(6, 1, 40);
    const auto [cl, cd] = Steady(a, 0.08);
    const double slope = 2 * kPi / (1 + 2 / 6.0 * 1.163), induced = cl * cl / (kPi * 6) * 1.046;
    std::printf("plain wing: slope %.3f theory %.3f; induced drag %.5f theory %.5f\n", cl / 0.08, slope, cd, induced);
    CHECK(std::fabs(cl / 0.08 / slope - 1) < 0.03 && std::fabs(cd / induced - 1) < 0.06);
    // Close to the ground a wing has less induced drag: C. Wieselsberger's factor, NACA TM 77, at a height of a tenth and a half of the span.
    for (const double h : {0.1, 0.5}) {
      Airframe low = Wing(6, 1, 40);
      const auto [l, d] = Steady(low, 0.08, 6 * h);
      const double sigma = (1 - 1.32 * h) / (1.05 + 7.4 * h), share = (d / (l * l)) / (cd / (cl * cl));
      std::printf("at %.1f spans above the ground: %.2f of the induced drag, Wieselsberger %.2f; lift %.2f times\n", h, share, 1 - sigma, l / cl);
      CHECK(l > cl && share < 1 && (h > 0.4 || std::fabs(share - (1 - sigma)) < 0.10));
    }
  }
  if (count < 2) return failed;
  if (count > 6 && !std::strcmp(args[2], "sticks")) {  // for scripts/aero/compare_jsbsim.py: speed, alpha, pull, step; then aileron, elevator and rudder for each step
    Plane p(args[1]);
    p.air.engines.clear();
    const double step = std::atof(args[6]);
    p.Start(std::atof(args[3]), std::atof(args[4]), 0), p.pull = std::atof(args[5]), p.quick = 1e3, p.held = 1e3;
    double roll, pitch, yaw;
    for (int i = 0; std::scanf("%lf %lf %lf", &roll, &pitch, &yaw) == 3; ++i) {
      std::printf("%.4f %.5f %.5f %.5f %.5f %.5f %.5f\n", i * step, p.Speed(), p.Alpha() / kDeg, p.Bank() / kDeg, p.Nose() / kDeg, -p.way.Yaw() / kDeg, p.place.Z());
      p.Stick(roll, pitch, yaw), p.Step(step);
    }
    return 0;
  }
  const bool report = count > 2 && !std::strcmp(args[2], "report");
  const double dt = 0.004;
  Plane start(args[1]);
  std::printf("%.3f kg, inertia %.3f %.3f %.3f, area %.3f, chord %.3f, span %.3f, centre at %.4f %.4f\n", start.mass, start.inertia(0, 0), start.inertia(1, 1), start.inertia(2, 2), start.air.Area(), start.air.Chord(), start.air.Span(), start.centre.X(), start.centre.Z());
  const auto settle = [&](Plane &p, double seconds, double bank, const auto &nose) { for (int i = 0; i < seconds / dt; ++i) p.Fly(bank, nose(p), dt); };

  // Level flight at several speeds: the throttle holds the height, the nose the speed.
  std::printf("level flight:  m/s  alpha  tail  throttle  thrust N  rpm  A  W  L/D\n");
  double watts15 = 0;
  for (const double v : {10.0, 12.0, 14.0, 16.0, 18.0, 22.0, 28.0}) {
    Plane p = start;
    p.Start(v, v < 15 ? 0.05 : -0.04, 0.5);
    double throttle = 0.4, nose = v < 15 ? 0.05 : -0.04;
    for (int i = 0; i < 40 / dt; ++i) {
      nose = std::clamp(nose + (-p.velocity.Z() * 0.10) * dt, -0.2, 0.35);
      throttle = std::clamp(throttle + (v - p.Speed()) * 0.15 * dt, 0.0, 1.0);
      p.Throttle(std::clamp(throttle + 0.12 * (v - p.Speed()), 0.0, 1.0)), p.Fly(0, nose - 0.05 * p.velocity.Z(), dt);
    }
    const auto &m = p.air.engines[0].motor;
    const double t = p.air.engines[0].throttle, w = m.current * t * m.battery;
    std::printf("             %5.1f  %5.1f  %4.1f  %5.2f  %6.2f  %6.0f  %5.1f  %5.0f  %4.1f   sink %.2f\n", p.Speed(), p.Alpha() / kDeg, (p.angle_[2] + p.angle_[3]) / 2 / kDeg, t, p.air.report.thrust, m.speed * 30 / kPi, m.current * t, w, p.mass * kG / p.air.report.thrust, -p.velocity.Z());
    CHECK(std::fabs(p.Speed() - v) < 0.3 && std::fabs(p.velocity.Z()) < 0.3);
    if (v == 16) watts15 = w;
  }
  CHECK(watts15 > 80 && watts15 < 260);

  // Full throttle: the thrust falls as the plane gets faster, until it is no more than the drag.
  double top = 0;
  {
    Plane p = start;
    p.Start(14, 0.05, 1);
    double nose = 0.03, first = 0;
    for (int i = 0; i < 40 / dt; ++i) {
      nose = std::clamp(nose - p.velocity.Z() * 0.05 * dt, -0.2, 0.2);
      p.Fly(0, nose - 0.03 * p.velocity.Z(), dt);
      if (i == int(0.5 / dt)) first = p.air.report.thrust;
    }
    top = p.Speed();
    std::printf("full throttle: %.1f m/s, thrust %.1f N after %.1f N at the start, drag %.1f N, %.0f rpm, %.1f A\n", top, p.air.report.thrust, first, p.air.report.drag, p.air.engines[0].motor.speed * 30 / kPi, p.air.engines[0].motor.current);
    CHECK(top > 25 && top < 40 && p.air.report.thrust < 0.6 * first && std::fabs(p.air.report.thrust - p.air.report.drag) < 1.0);
    // Straight down without a motor it finds a highest speed as well.
    Plane d = start;
    d.Start(20, 0, 0), d.way = Quaterniond(0, 80 * kDeg, 0), d.velocity = d.way.RotateVector(Vector3d(20, 0, 0));
    settle(d, 15, 0, [](const Plane &) { return -80 * kDeg; });
    std::printf("diving at 80 degrees, motor off: %.1f m/s, propeller %.0f rpm, %s\n", d.Speed(), d.air.engines[0].motor.speed * 30 / kPi, d.air.Broken(0) || d.air.Broken(1) ? "broken" : "whole");
    CHECK(d.Speed() > 30 && d.Speed() < 75);
  }
  // Gliding, climbing.
  {
    double best = 0;
    for (const double v : {10.0, 12.0, 14.0, 17.0}) {
      Plane p = start;
      p.Start(v, 0.05, 0);
      double nose = -0.05;
      for (int i = 0; i < 30 / dt; ++i) nose = std::clamp(nose + (p.Speed() - v) * 0.02 * dt, -0.5, 0.2), p.Fly(0, nose + 0.03 * (p.Speed() - v), dt);
      const double glide = std::hypot(p.velocity.X(), p.velocity.Y()) / -p.velocity.Z();
      std::printf("gliding at %.1f m/s: sinks %.2f m/s, %.1f to 1\n", p.Speed(), -p.velocity.Z(), glide);
      best = std::max(best, glide);
    }
    CHECK(best > 7 && best < 15);
    Plane p = start;
    p.Start(14, 0.05, 1);
    settle(p, 12, 0, [](const Plane &) { return 60 * kDeg; });
    std::printf("climbing with the nose at 60 degrees: %.1f m/s up at %.1f m/s\n", p.velocity.Z(), p.Speed());
    CHECK(p.velocity.Z() > 5 && p.velocity.Z() < 22);
  }
  // Slower and slower without a motor, one degree of the nose a second: where the lift ends.
  {
    Plane p = start;
    p.Start(13, 0.06, 0);
    double nose = 0.0, slowest = 0, highest = 0, at = 0;
    bool gone = false;
    for (int i = 0; i < 45 / dt && !gone; ++i) {
      nose += 1.0 * kDeg * dt;
      p.Fly(0, nose, dt);
      const double cl = p.force.Dot(p.way.RotateVectorReverse(Vector3d::UnitZ)) / (0.5 * p.density * p.Speed() * p.Speed() * p.air.Area());
      if (cl > highest) highest = cl, at = p.Alpha(), slowest = std::sqrt(2 * p.mass * kG / (p.density * p.air.Area() * cl));
      gone = p.air.report.stalled > 0.6 || p.Alpha() > 0.6;
    }
    std::printf("stall: %.1f m/s, highest lift coefficient %.2f at %.1f degrees; %.0f %% of the wing stalled\n", slowest, highest, at / kDeg, p.air.report.stalled * 100);
    for (const auto &s : p.air.Spanwise()) if (report) std::printf("    y %6.3f  cl %.2f  stalled %.2f\n", s[0], s[1], s[2]);
    CHECK(slowest > 7 && slowest < 11 && highest > 1.0 && highest < 1.4 && at > 11 * kDeg && at < 22 * kDeg);
    // Letting go brings it back.
    for (int i = 0; i < 1 / dt; ++i) p.Stick(0, -0.05, 0), p.Step(dt);
    settle(p, 5, 0, [](const Plane &) { return -0.12; });
    std::printf("after letting go: %.1f m/s, alpha %.1f degrees, %.0f %% stalled\n", p.Speed(), p.Alpha() / kDeg, p.air.report.stalled * 100);
    CHECK(p.air.report.stalled < 0.1 && p.Speed() > 10);
  }
  // Past the stall a wing that goes down has less lift than the other one: it keeps turning by itself, which is how a spin lives.
  {
    Plane p = start;
    const auto roll = [&](double alpha) {
      Airframe a = p.air;
      Motion m;
      m.through = Vector3d(12 * std::cos(alpha), 0, -12 * std::sin(alpha)), m.turning = {0, 0, 0};
      double moment = 0;
      for (int i = 0; i < 600; ++i) m.turning.X() = 0.6 * std::min(i / 100.0, 1.0), moment = a.Step(m, dt).torque.X() * 1.0;
      m.turning.X() = 0;
      for (int i = 0; i < 600; ++i) moment -= i == 599 ? a.Step(m, dt).torque.X() : (a.Step(m, dt), 0);
      return moment / (0.5 * 1.225 * 144 * a.Area() * a.Span()) / (0.6 * a.Span() / 24);
    };
    std::printf("roll damping:");
    for (const double a : {2.0, 8.0, 14.0, 17.0, 20.0, 25.0}) std::printf("  %.0f deg %.2f", a, roll(a * kDeg));
    std::printf("\n");
    CHECK(roll(2 * kDeg) < -0.35 && roll(2 * kDeg) > -0.65);
    // Air from the left turns the nose to the left and lifts the left wing.
    Motion m;
    m.through = {14, 0.7, -0.6};
    Airframe a = p.air;
    Wrench w;
    for (int i = 0; i < 600; ++i) w = a.Step(m, dt);
    std::printf("air from the left: %.2f Nm to the left, %.2f Nm of roll to the right, %.2f N\n", w.torque.Z(), w.torque.X(), w.force.Y());
    CHECK(w.torque.Z() > 0.1 && w.torque.X() > 0.05 && w.force.Y() < -0.2);
  }
  for (const double yaw : {0.1, 0.2, 0.3}) for (const double aileron : {0.0, -0.4}) {
    Plane p = start;
    p.Start(10, 0.15, 0);
    double turned = 0;
    for (int i = 0; i < 8 / dt; ++i) {
      p.Stick(aileron, 0.45, yaw), p.Step(dt);
      if (i > 3 / dt) turned += p.way.RotateVector(p.turning).Z() * dt;
    }
    std::printf("stick back, yaw %.1f, aileron %.1f: turns %.0f degrees/s, alpha %.0f degrees, bank %.0f, sinks %.1f m/s at %.1f m/s, %.0f %% stalled\n", yaw, aileron, turned / 5 / kDeg, p.Alpha() / kDeg, p.Bank() / kDeg, -p.velocity.Z(), p.Speed(), p.air.report.stalled * 100);
    for (int i = 0; i < 1.5 / dt; ++i) p.Stick(0, -0.2, std::copysign(0.25, p.turning.Z())), p.Step(dt);
    settle(p, 5, 0, [](const Plane &) { return -0.1; });
    CHECK(p.turning.Length() < 0.5 && p.air.report.stalled < 0.1);
  }
  // Rolling, turning, looping.
  {
    for (const double v : {14.0, 22.0}) {
      Plane p = start;
      p.Start(v, 0.04, 0.6);
      settle(p, 2, 0, [](const Plane &) { return 0.05; });
      double rate = 0;
      for (int i = 0; i < 0.8 / dt; ++i) p.Stick(0.35, 0.02, 0), p.Step(dt), rate = std::max(rate, p.turning.X());
      std::printf("20 degrees of aileron at %.0f m/s: %.0f degrees/s, pb/2V %.3f\n", p.Speed(), rate / kDeg, rate * p.air.Span() / 2 / p.Speed());
      CHECK(rate / kDeg > 60 && rate / kDeg < 400);
    }
    Plane p = start;
    p.Start(18, 0.05, 0.75);
    double nose = 0.08, load = 0;
    const double bank = 60 * kDeg;
    for (int i = 0; i < 25 / dt; ++i) nose = std::clamp(nose - p.velocity.Z() * 0.08 * dt, -0.2, 0.4), p.Fly(bank, nose - 0.05 * p.velocity.Z(), dt), load = p.force.Z() / p.mass / kG;
    const double yaw = -p.way.RotateVector(p.turning).Z(), radius = p.Speed() / yaw;
    std::printf("banked at %.0f degrees: %.2f g, radius %.1f m at %.1f m/s, theory %.1f m; %.1f m/s up\n", p.Bank() / kDeg, load, radius, p.Speed(), std::pow(p.Speed(), 2) / kG / std::tan(p.Bank()), p.velocity.Z());
    CHECK(std::fabs(load - 2) < 0.35 && std::fabs(radius / (std::pow(p.Speed(), 2) / kG / std::tan(p.Bank())) - 1) < 0.2);
    Plane loop = start;
    loop.Start(24, 0.02, 1);
    double turned = 0, most = 0, low = 1e9, high = 0;
    int i = 0;
    for (; i < 8 / dt && turned < 2 * kPi; ++i) loop.Stick(0, 0.22, 0), loop.Step(dt), turned -= loop.turning.Y() * dt, most = std::max(most, loop.force.Z() / loop.mass / kG), low = std::min(low, loop.Speed()), high = std::max(high, loop.place.Z());
    std::printf("loop from 24 m/s: %.1f s, %.0f m high, up to %.1f g, slowest %.1f m/s\n", i * dt, high, most, low);
    CHECK(turned > 2 * kPi && high > 5 && high < 60);
    // Pulling hard out of a dive bends the wings more than they can bear.
    Plane hard = start;
    hard.Start(45, 0, 0), hard.held = 10;
    double worst = 0;
    for (int i = 0; i < 1 / dt; ++i) hard.Stick(0, 0.49, 0), hard.Step(dt), worst = std::max(worst, hard.force.Z() / hard.mass / kG);
    std::printf("full stick at 45 m/s with endless servos: up to %.0f g, %s\n", worst, hard.air.Broken(0) || hard.air.Broken(1) ? "the wings break" : "the wings hold");
    CHECK(hard.air.Broken(0) || hard.air.Broken(1));
  }
  std::puts(failed ? "airframe: FAIL" : "airframe: PASS");
  return failed;
}

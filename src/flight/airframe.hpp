// The flight of an aeroplane: all forces of the air on it, from how it moves through that air. Wings and tails are cut into
// slices; every slice sees the vortices that all slices leave behind (Prandtl's lifting line, solved in time), so that the downwash
// on the tail, the induced drag, a stall that starts at one place and spreads, spins and the cushion of air above the ground
// come out by themselves. No simulator in here: the system of Gazebo, the tests and scripts all use this. SI units; x forwards, y left, z up.
#pragma once

#include <functional>
#include <string>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>

#include "profile.hpp"

namespace robosim::flight {

using gz::math::Pose3d;
using gz::math::Vector3d;

struct Control {
  std::string joint;
  double share = 0.25, from = 0, to = 1, gain = 1;
  double angle = 0;   // of the joint, now
  double torque = 0;  // that the air puts on the joint, along its positive angle
};

struct Surface {
  std::string name;
  Pose3d pose;  // the middle of the quarter chord line: x forwards, y along the span, z up
  double span = 1, root = 0.2, tip = 0.2;
  int strips = 6;
  bool main = false;
  Profile profile;
  std::vector<Control> controls;
};

struct Engine {
  std::string joint;
  Pose3d pose;  // the hub; x is the direction of the thrust
  Propeller propeller;
  Motor motor;
  double turn = 1;  // 1: clockwise seen from behind
  double throttle = 0, speed_share = 1, thrust_share = 1;  // faults make the shares smaller
  PropellerLoad load;
};

/// A piece of the body in the air from the side.
struct Station {
  Vector3d at;
  double side = 0, top = 0;  // m2, drag coefficient included
};

struct Motion {
  Vector3d through;  // of the origin through the air, m/s
  Vector3d turning;  // rad/s
  /// How much the air at a place moves otherwise than at the origin; may be empty.
  std::function<Vector3d(const Vector3d &)> differs;
  double density = 1.225;
  Vector3d up{0, 0, 1};
  double height = 1e9;  // of the origin above the ground below it
};

struct Wrench {
  Vector3d force, torque;  // about the origin
};

struct Report {
  double lift = 0, drag = 0, thrust = 0, current = 0, alpha = 0, stalled = 0, bending = 0;
};

class Airframe {
 public:
  std::vector<Surface> surfaces;
  std::vector<Engine> engines;
  std::vector<Station> stations;
  Vector3d body_drag, body_centre;
  double body_volume = 0;
  double strength = 0;  // Nm at the root of a wing before it breaks; 0: never
  double wing_mass = 0; // kg of one half, whose weight relieves the root

  /// Call once the parts are there.
  void Ready() {
    slices_.clear();
    for (size_t n = 0; n < surfaces.size(); ++n) {
      const Surface &s = surfaces[n];
      const double width = s.span / s.strips;
      for (int i = 0; i < s.strips; ++i) {
        Slice p;
        p.surface = n, p.along = (i + 0.5) / s.strips, p.width = width;
        p.chord = s.root + (s.tip - s.root) * std::fabs(2 * p.along - 1);
        p.at = s.pose.CoordPositionAdd(Vector3d(0, (p.along - 0.5) * s.span, 0));
        p.x = s.pose.Rot().RotateVector(Vector3d::UnitX), p.y = s.pose.Rot().RotateVector(Vector3d::UnitY), p.z = s.pose.Rot().RotateVector(Vector3d::UnitZ);
        p.left_end = p.at + p.y * (width / 2), p.right_end = p.at - p.y * (width / 2);
        slices_.push_back(p);
      }
    }
    for (Slice &a : slices_)
      for (size_t j = 0; j < slices_.size(); ++j) {
        const double gap = 0.15 * a.chord;
        if ((a.left_end - slices_[j].right_end).Length() < gap) a.beside[0] = int(j);
        if ((a.right_end - slices_[j].left_end).Length() < gap) a.beside[1] = int(j);
      }
    area_ = chord_ = span_ = 0;
    for (const Slice &p : slices_)
      if (surfaces[p.surface].main) area_ += p.chord * p.width, chord_ += p.chord * p.chord * p.width, span_ = std::max(span_, 2 * std::fabs(p.at.Y()) + p.width);
    if (area_ > 0) chord_ /= area_;
    for (Slice &p : slices_)
      if (area_ <= 0) chord_ = std::max(chord_, p.chord), span_ = std::max(span_, surfaces[p.surface].span);
    pull_.assign(slices_.size() * slices_.size(), Vector3d::Zero);
    seen_ = Vector3d::Zero;
    broken_[0] = broken_[1] = false;
  }

  Wrench Step(const Motion &air, double dt) {
    Wrench out;
    report = {};
    wings_lift_ = 0;
    const double rho = air.density, speed = air.through.Length();
    const auto differs = [&](const Vector3d &at) { return air.differs ? air.differs(at) : Vector3d::Zero; };

    for (Engine &g : engines) {
      const auto &q = g.pose.Rot();
      const Vector3d hub = q.RotateVectorReverse(air.through + air.turning.Cross(g.pose.Pos()) + differs(g.pose.Pos())), rate = q.RotateVectorReverse(air.turning);
      g.load = g.propeller.Load(g.motor.speed, hub.X(), hub.Y(), hub.Z(), rate.Y(), rate.Z(), g.turn, rho);
      for (double *v : {&g.load.thrust, &g.load.torque, &g.load.induced, &g.load.side[0], &g.load.side[1], &g.load.bend[0], &g.load.bend[1]}) *v *= g.thrust_share;
      g.motor.Step(g.throttle * g.speed_share, g.load.torque, dt);
      const Vector3d push = q.RotateVector(Vector3d(g.load.thrust, g.load.side[0], g.load.side[1])), axis = q.RotateVector(Vector3d::UnitX);
      out.force += push;
      // The motor turns the plane the other way, and the disk is a gyroscope.
      out.torque += g.pose.Pos().Cross(push) + q.RotateVector(Vector3d(-g.turn * g.motor.torque, g.load.bend[0], g.load.bend[1])) -
                    air.turning.Cross(axis * (g.turn * g.motor.inertia * g.motor.speed));
      report.thrust += g.load.thrust, report.current += g.motor.current * g.motor.share;  // what the battery gives
    }

    // The vortices behind follow the air. Quick changes of the lift reach them after about one and a half chords.
    const size_t n = slices_.size();
    const bool flying = speed > 1.5 && n > 0;
    // Slanting to the side they would need a lattice over the chord as well; so they stay in the planes along the body.
    Vector3d back(-air.through.X(), 0, -air.through.Z());
    back = flying && back.Length() > 0.3 * speed ? back.Normalized() : -Vector3d::UnitX;
    const bool near = flying && air.height < 1.5 * span_ && air.height > -1;
    if (flying && (near || near_ || (back - seen_).SquaredLength() > 1e-5)) Lay(back, near ? &air : nullptr), seen_ = back, near_ = near;
    for (Surface &s : surfaces)
      for (Control &c : s.controls) c.torque = 0;

    const double way = speed * dt / (1.5 * std::max(chord_, 1e-3));
    const int rounds = std::clamp(int(std::ceil(way / 0.08)), 1, 8);
    const double follow = 1 - std::exp(-way / rounds);
    for (Slice &p : slices_) p.flow = Flow(p, air);
    for (int round = 0; round < rounds; ++round) {
      for (size_t i = 0; i < n; ++i) {
        Slice &p = slices_[i];
        p.wash = Vector3d::Zero;
        if (flying)
          for (size_t j = 0; j < n; ++j) p.wash += pull_[i * n + j] * slices_[j].shed;
        const double most = 0.6 * speed;
        if (const double size = p.wash.Length(); size > most) p.wash *= most / size;
      }
      const bool last = round + 1 == rounds;
      for (Slice &p : slices_) Force(p, air, last ? dt : 0, last ? &out : nullptr);
      // Stalled flow comes in patches about as wide as the chord, not in single slices.
      for (Slice &p : slices_) {
        double around = 0, left = 0, sum = 0;
        for (const int j : p.beside)
          if (j >= 0) around += slices_[j].circulation, left += slices_[j].memory.left, sum += 1;
        if (sum > 0) around /= sum, left /= sum;
        const double mixed = sum > 0 ? 0.5 * std::max(p.memory.left, left) : 0;
        p.shed += (p.circulation + (around - p.circulation) * mixed - p.shed) * follow;
        p.near = sum > 0 ? left : p.memory.left;
      }
      if (last)
        for (Slice &p : slices_) p.memory.left += (p.near - p.memory.left) * 0.5 * (1 - std::exp(-speed * dt / p.chord * std::min(p.chord / p.width, 4.0)));
      if (!flying)
        for (Slice &p : slices_) p.shed *= std::exp(-dt / 0.3);
    }
    if (area_ > 0) report.alpha /= area_, report.stalled /= area_;
    // The half of a straight wing that goes ahead lifts more, which lines of vortices along the body do not show: USAF Stability and
    // Control DATCOM, 5.1.2.1, for wings about six times as long as wide.
    if (speed > 1.5) out.torque.X() += 0.06 * wings_lift_ * span_ * std::clamp(air.through.Y() / speed, -0.5, 0.5);
    Bend(air, dt, out);

    const Vector3d hull = air.through + air.turning.Cross(body_centre);
    const Vector3d resist = -0.5 * rho * Vector3d(body_drag.X() * std::fabs(hull.X()) * hull.X(), body_drag.Y() * std::fabs(hull.Y()) * hull.Y(),
                                                  body_drag.Z() * std::fabs(hull.Z()) * hull.Z());
    out.force += resist, out.torque += body_centre.Cross(resist);
    for (const Station &s : stations) {
      const Vector3d v = air.through + air.turning.Cross(s.at) + differs(s.at);
      const double across = std::hypot(v.Y(), v.Z());
      const Vector3d f(0, -0.5 * rho * s.side * across * v.Y(), -0.5 * rho * s.top * across * v.Z());
      out.force += f, out.torque += s.at.Cross(f);
    }
    out.torque += BodyMoment(body_volume, air.through, rho);
    Vector3d pushed;
    for (const Engine &g : engines) pushed += g.pose.Rot().RotateVector(Vector3d(g.load.thrust, g.load.side[0], g.load.side[1]));
    if (speed > 0.5) report.drag = -(out.force - pushed).Dot(air.through / speed);
    return out;
  }

  double Area() const { return area_; }
  double Chord() const { return chord_; }
  double Span() const { return span_; }
  bool Broken(int side) const { return broken_[side]; }  // 0: left, 1: right
  /// The lift coefficient of each slice of the wings, by its place along the span.
  std::vector<std::array<double, 3>> Spanwise() const {
    std::vector<std::array<double, 3>> out;
    for (const Slice &p : slices_)
      if (surfaces[p.surface].main) out.push_back({p.at.Y(), p.lift, p.memory.left});
    return out;
  }
  Report report;

 private:
  struct Slice {
    size_t surface = 0;
    double along = 0, width = 0, chord = 0;
    Vector3d at, x, y, z, left_end, right_end;
    Memory memory;
    double circulation = 0, shed = 0, lift = 0, near = 0;
    int beside[2] = {-1, -1};  // slices that go on where this one ends
    Vector3d flow, wash, force;
  };

  /// The air that a vortex moves which starts at `from` and goes on for ever along `along`, per circulation.
  static Vector3d Leg(const Vector3d &p, const Vector3d &from, const Vector3d &along, double core) {
    const Vector3d r = p - from;
    const double size = r.Length();
    return along.Cross(r) / (4 * kPi * (size * (size - r.Dot(along)) + core * core));
  }
  static Vector3d Piece(const Vector3d &p, const Vector3d &from, const Vector3d &to, double core) {
    const Vector3d a = p - from, b = p - to, whole = to - from, side = a.Cross(b);
    const double la = std::max(a.Length(), 1e-6), lb = std::max(b.Length(), 1e-6);
    return side * (whole.Dot(a / la - b / lb) / (4 * kPi * (side.SquaredLength() + core * core * whole.SquaredLength())));
  }

  /// What the vortices of every slice do at every other one; over the ground also what their mirror images do.
  void Lay(const Vector3d &back, const Motion *ground) {
    const size_t n = slices_.size();
    for (size_t i = 0; i < n; ++i) {
      const Slice &to = slices_[i];
      const auto from = [&](const Slice &by, const Vector3d &p, bool image) {
        const bool own = to.surface == by.surface || std::fabs((to.at - by.at).X()) < 0.3 * (to.chord + by.chord);
        const double core = image ? 0.05 : own ? 0.002 : 0.10 * by.chord;
        // Positive circulation lifts: the vortex comes in from behind on the left and leaves on the right.
        Vector3d w = Leg(p, by.right_end, back, core) - Leg(p, by.left_end, back, core);
        if (!own || image) w += Piece(p, by.left_end, by.right_end, core);
        return w;
      };
      const double depth = ground ? 2 * std::max(ground->height + to.at.Dot(ground->up), 0.01) : 0;
      for (size_t j = 0; j < n; ++j) {
        Vector3d w = from(slices_[j], to.at, false);
        if (ground) {
          const Vector3d mirrored = from(slices_[j], to.at - ground->up * depth, true);
          w += mirrored - ground->up * (2 * mirrored.Dot(ground->up));
        }
        pull_[i * n + j] = w;
      }
    }
  }

  /// The air at a slice without the wings' own vortices.
  Vector3d Flow(const Slice &p, const Motion &air) const {
    Vector3d v = air.through + air.turning.Cross(p.at);
    if (air.differs) v += air.differs(p.at);
    for (const Engine &g : engines) {  // the air that a propeller draws in, and blows away turning
      if (g.load.induced == 0) continue;
      const Vector3d behind = g.pose.Rot().RotateVectorReverse(p.at - g.pose.Pos());
      const double radius = g.propeller.diameter / 2, away = std::hypot(behind.Y(), behind.Z()), far = behind.X() / std::hypot(behind.X(), radius);
      const double wide = behind.X() < 0 ? radius * 0.85 : radius * 1.1;
      const double inside = std::clamp((wide + p.width / 2 - away) / p.width, 0.0, 1.0);
      if (inside <= 0) continue;
      Vector3d more(inside * g.load.induced * (1 - far), 0, 0);
      if (behind.X() < 0 && away > 1e-3) {
        const double flow = std::max(std::fabs(g.pose.Rot().RotateVectorReverse(air.through).X() + g.load.induced), 2.0);
        const double turning = std::clamp(inside * g.load.torque / (air.density * kPi * radius * radius * flow * 0.7 * radius), -8.0, 8.0) * std::min(away / (0.35 * radius), 1.0);
        more -= Vector3d(0, -behind.Z(), behind.Y()) / away * (g.turn * turning);
      }
      v += g.pose.Rot().RotateVector(more);
    }
    return v;
  }

  void Force(Slice &p, const Motion &air, double dt, Wrench *out) {
    Surface &s = surfaces[p.surface];
    const Vector3d v = p.flow - p.wash;
    const double vx = v.Dot(p.x), vz = v.Dot(p.z), rate = air.turning.Dot(p.y);  // nose down is a positive rate
    const double v2 = vx * vx + vz * vz, size = std::sqrt(v2);
    if (size < 0.05) {
      p.circulation = p.lift = 0;
      return;
    }
    double deflection = 0, share = 0;
    Control *moved = nullptr;
    for (Control &c : s.controls)
      if (p.along >= c.from && p.along <= c.to) deflection = c.angle * c.gain, share = c.share, moved = &c;
    // While it pitches, the lift belongs to the air at three quarters of the chord.
    const double alpha = std::atan2(-(vz + rate * p.chord / 2), vx), shift = Profile::Move(deflection, share).shift;
    const double follows = dt > 0 ? p.memory.Step(s.profile, alpha, shift, size, p.chord, dt) : alpha - p.memory.behind;
    auto k = s.profile.At(alpha, follows, p.memory.left, deflection, share, size * p.chord / 1.5e-5);
    k.moment += (1 - k.stalled) * kPi / 8 * std::clamp(rate * p.chord / std::max(size, 2.0), -0.5, 0.5);
    const bool gone = s.main && broken_[p.at.Y() < 0] && std::fabs(p.at.Y()) > 0.12 * span_;
    if (gone) k = {};
    p.circulation = 0.5 * size * p.chord * k.lift, p.lift = k.lift;
    if (!out) return;
    const double pressure = 0.5 * air.density * v2 * p.chord * p.width;
    const Vector3d up = (p.x * -vz + p.z * vx) / size, aft = (p.x * -vx + p.z * -vz) / size;
    p.force = up * (k.lift * pressure) + aft * (k.drag * pressure);
    out->force += p.force, out->torque += p.at.Cross(p.force) - p.y * (k.moment * pressure * p.chord);
    if (moved) moved->torque += k.hinge * 0.5 * air.density * v2 * share * share * p.chord * p.chord * p.width * moved->gain;
    report.lift += k.lift * pressure * std::fabs(p.z.Z());
    if (s.main) wings_lift_ += (1 - k.stalled) * p.force.Z();
    if (s.main) report.alpha += alpha * p.chord * p.width, report.stalled += k.stalled * p.chord * p.width;
  }

  /// How hard the roots of the wings are bent, and whether one breaks.
  void Bend(const Motion &, double, const Wrench &total) {
    if (strength <= 0) return;
    double moment[2] = {0, 0}, half = span_ / 2;
    for (const Slice &p : slices_)
      if (surfaces[p.surface].main) moment[p.at.Y() < 0] += p.force.Z() * std::fabs(p.at.Y());
    const double relief = mass > 0 ? wing_mass * total.force.Z() / mass * 0.45 * half : 0;
    for (int side : {0, 1}) {
      const double share = std::fabs(moment[side] - relief) / strength;
      report.bending = std::max(report.bending, share);
      if (share > 1) broken_[side] = true;
    }
  }

  std::vector<Slice> slices_;
  std::vector<Vector3d> pull_;
  Vector3d seen_;
  bool near_ = false, broken_[2] = {false, false};
  double area_ = 0, chord_ = 0, span_ = 0, wings_lift_ = 0;

 public:
  double mass = 0;  // of the whole aeroplane, for the bending of the wings
};

}  // namespace robosim::flight

// Gazebo's joints as Jolt's constraints. Springs, dampers and motors are solved with all else, so that stiff ones do not shake.
#include <Jolt/Jolt.h>
//
#include <Jolt/Physics/Constraints/FixedConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/PointConstraint.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/Constraints/SliderConstraint.h>

#include <algorithm>
#include <cmath>
#include <set>

#include "world.hpp"

namespace robosim::jolt {
namespace {
constexpr double TURN = 2 * M_PI;
double Around(double angle, double centre) { return angle - TURN * std::round((angle - centre) / TURN); }
V3 Across(const V3 &axis) { return axis.unitOrthogonal(); }
float Most(double limit) { return limit < 1e30 ? float(std::max(limit, 0.)) : FLT_MAX; }

void Target(JPH::HingeConstraint &c, double velocity, double position) { c.SetTargetAngularVelocity(float(velocity)), c.SetTargetAngle(float(position)); }
void Target(JPH::SliderConstraint &c, double velocity, double position) { c.SetTargetVelocity(float(velocity)), c.SetTargetPosition(float(position)); }
void Friction(JPH::HingeConstraint &c, double most) { c.SetMaxFrictionTorque(float(most)); }
void Friction(JPH::SliderConstraint &c, double most) { c.SetMaxFrictionForce(float(most)); }

template <typename C> void Drive(C &c, const Joint::Axis &a, double local) {
  auto &motor = c.GetMotorSettings();
  const bool spring = a.damping > 0 || a.stiffness > 0;
  Friction(c, a.friction);
  if (a.wanted) {
    motor.SetForceLimit(Most(a.effort));
    motor.SetTorqueLimit(Most(a.effort));
    c.SetMotorState(JPH::EMotorState::Velocity);
    Target(c, *a.wanted, 0);
  } else if (spring) {
    motor.SetForceLimit(FLT_MAX);
    motor.SetTorqueLimit(FLT_MAX);
    motor.mSpringSettings = JPH::SpringSettings(JPH::ESpringMode::StiffnessAndDamping, float(a.stiffness), float(a.damping));
    c.SetMotorState(JPH::EMotorState::PositionAndVelocity);
    double away = a.stiffness > 0 ? a.position - a.rest : 0;
    if constexpr (std::is_same_v<C, JPH::HingeConstraint>) away = std::clamp(away, -3., 3.);
    Target(c, 0, local - away);
  } else {
    c.SetMotorState(JPH::EMotorState::Off);
  }
}
}  // namespace

Iso Joint::ParentFrame() const { return parent ? parent->Pose() * inParent : inParent; }
Iso Joint::ChildFrame() const { return child->Pose() * inChild; }

V3 Joint::WorldAxis(std::size_t dof) const {
  if (kind == Kind::Ball) return ParentFrame().linear().col(dof);
  if (kind == Kind::Universal && dof == 1) return ChildFrame().linear() * axes[1].axis;
  return ParentFrame().linear() * axes[dof].axis;
}

void Joint::Create() {
  if (constraint || parent == child || (child->fixed && (!parent || parent->fixed))) return;
  auto &one = parent ? *parent->body : JPH::Body::sFixedToWorld;
  auto &two = *child->body;
  const auto p1 = rvec(inParent.translation() - (parent ? parent->com : V3(V3::Zero()))), p2 = rvec(inChild.translation() - child->com);
  const auto in1 = [&](const V3 &v) { return vec(V3(inParent.linear() * v)).Normalized(); };
  const auto in2 = [&](const V3 &v) { return vec(V3(inChild.linear() * v)).Normalized(); };
  const auto space = JPH::EConstraintSpace::LocalToBodyCOM;
  if (kind == Kind::Fixed) {
    JPH::FixedConstraintSettings s;
    s.mSpace = space, s.mPoint1 = p1, s.mPoint2 = p2;
    s.mAxisX1 = in1(V3::UnitX()), s.mAxisY1 = in1(V3::UnitY()), s.mAxisX2 = in2(V3::UnitX()), s.mAxisY2 = in2(V3::UnitY());
    constraint = s.Create(one, two);
  } else if (kind == Kind::Hinge) {
    const auto &a = axes[0];
    // Jolt knows angles within half a turn of its zero, so that is put where the limits are.
    const bool low = std::isfinite(a.lower), high = std::isfinite(a.upper);
    zero = low && high && a.upper - a.lower < TURN - 0.2 ? (a.lower + a.upper) / 2 : low ? a.lower : high ? a.upper : 0;
    const V3 normal = Across(a.axis);
    JPH::HingeConstraintSettings s;
    s.mSpace = space, s.mPoint1 = p1, s.mPoint2 = p2, s.mHingeAxis1 = in1(a.axis), s.mHingeAxis2 = in2(a.axis);
    s.mNormalAxis1 = in1(normal), s.mNormalAxis2 = in2(Eigen::AngleAxisd(-zero, a.axis) * normal);
    constraint = s.Create(one, two);
  } else if (kind == Kind::Slider) {
    const auto &a = axes[0];
    JPH::SliderConstraintSettings s;
    s.mSpace = space, s.mPoint1 = p1, s.mPoint2 = p2, s.mSliderAxis1 = in1(a.axis), s.mSliderAxis2 = in2(a.axis);
    s.mNormalAxis1 = in1(Across(a.axis)), s.mNormalAxis2 = in2(Across(a.axis));
    constraint = s.Create(one, two);
  } else if (kind == Kind::Ball) {
    JPH::PointConstraintSettings s;
    s.mSpace = space, s.mPoint1 = p1, s.mPoint2 = p2;
    constraint = s.Create(one, two);
  } else {
    using S = JPH::SixDOFConstraintSettings;
    S s;
    s.mSpace = space, s.mPosition1 = p1, s.mPosition2 = p2, s.mSwingType = JPH::ESwingType::Pyramid;
    s.mAxisX1 = in1(axes[1].axis), s.mAxisY1 = in1(axes[0].axis), s.mAxisX2 = in2(axes[1].axis), s.mAxisY2 = in2(axes[0].axis);
    for (auto axis : {S::TranslationX, S::TranslationY, S::TranslationZ, S::RotationZ}) s.MakeFixedAxis(axis);
    const auto limit = [&](S::EAxis axis, const Axis &a) {
      if (std::isfinite(a.lower) || std::isfinite(a.upper)) s.SetLimitedAxis(axis, float(std::max(a.lower, -M_PI)), float(std::min(a.upper, M_PI)));
    };
    limit(S::RotationX, axes[1]);
    limit(S::RotationY, axes[0]);
    constraint = s.Create(one, two);
  }
  child->world->system->AddConstraint(constraint);
}

void Joint::Remove() {
  if (constraint) child->world->system->RemoveConstraint(constraint);
  constraint = nullptr;
}

/// How fast a unit of force (or torque) along an axis makes the two bodies: 1 / the mass that it feels.
double Joint::Ease(std::size_t dof, const V3 &axis) const {
  (void)dof;
  double sum = 0;
  for (auto *r : {parent, child}) {
    if (!r || r->fixed) continue;
    const auto *m = r->body->GetMotionProperties();
    const auto turn = r->body->GetInverseInertia();
    const auto felt = [&](const V3 &t) { return t.dot(vec(turn.Multiply3x3(vec(t)))); };
    sum += kind == Kind::Slider ? m->GetInverseMass() + felt((ChildFrame().translation() - r->Centre()).cross(axis)) : felt(axis);
  }
  return sum;
}

void Joint::Push(std::size_t dof, double force) {
  if (force == 0 || !constraint) return;
  const V3 f = WorldAxis(dof) * force;
  const auto at = rvec(ChildFrame().translation());
  for (auto *r : {parent, child}) {
    if (!r || r->fixed) continue;
    const auto way = vec(r == child ? f : V3(-f));
    if (kind == Kind::Slider) r->body->AddForce(way, at);
    else r->body->AddTorque(way);
  }
}

void Joint::Before(double step) {
  dt = step;
  if (!constraint) return;
  for (std::size_t i = 0; i < axes.size(); ++i) {
    auto &a = axes[i];
    if (a.mimic) {
      if (auto l = a.mimic->leader.lock(); l && a.mimic->dof < l->axes.size()) {
        const auto &from = l->axes[a.mimic->dof];
        const double to = a.mimic->multiplier * (from.position - a.mimic->reference) + a.mimic->offset;
        a.wanted = a.mimic->multiplier * from.velocity + 0.2 * (to - a.position) / dt;
      }
    }
    a.applied = a.wanted ? 0 : std::clamp(a.force, -a.effort, a.effort);
    double push = a.applied;
    const bool simple = kind == Kind::Hinge || kind == Kind::Slider;
    const bool spring = a.damping > 0 || a.stiffness > 0;
    if (a.friction > 0 && !a.wanted && (spring || !simple)) {
      const double stop = std::abs(a.velocity) / (dt * Ease(i, WorldAxis(i)));
      push -= std::copysign(std::min(a.friction, stop), a.velocity);
    }
    if (!simple) {
      const double ease = Ease(i, WorldAxis(i));
      if (a.wanted) push += std::clamp((*a.wanted - a.velocity) / (dt * ease), -a.effort, a.effort);
      else if (spring)
        push -= (a.stiffness * (a.position + a.velocity * dt - a.rest) + a.damping * a.velocity) / (1 + dt * ease * (a.damping + dt * a.stiffness));
    }
    Push(i, push);
  }
  if (kind == Kind::Hinge) {
    auto &c = static_cast<JPH::HingeConstraint &>(*constraint);
    const auto &a = axes[0];
    const double local = Around(a.position - zero, 0), shift = a.position - local;
    c.SetLimits(a.position - a.lower < 1 ? float(std::max(a.lower - shift, -M_PI)) : -JPH::JPH_PI,
                a.upper - a.position < 1 ? float(std::min(a.upper - shift, M_PI)) : JPH::JPH_PI);
    Drive(c, a, local);
  } else if (kind == Kind::Slider) {
    auto &c = static_cast<JPH::SliderConstraint &>(*constraint);
    const auto &a = axes[0];
    c.SetLimits(std::isfinite(a.lower) ? float(a.lower) : -FLT_MAX, std::isfinite(a.upper) ? float(a.upper) : FLT_MAX);
    Drive(c, a, a.position);
  }
}

double Joint::Position(std::size_t dof, double expected) const {
  const Iso way = ParentFrame().inverse() * ChildFrame();
  if (kind == Kind::Slider) return way.translation().dot(axes[0].axis);
  if (kind == Kind::Ball) {
    const Eigen::AngleAxisd turn(way.linear());
    return turn.axis()[dof] * turn.angle();
  }
  double angle;
  if (kind == Kind::Hinge) {
    const Eigen::Quaterniond q(way.linear());
    angle = 2 * std::atan2(q.vec().dot(axes[0].axis), q.w());
  } else {
    const V3 &a = axes[0].axis, &b = axes[1].axis;
    const V3 to = dof == 0 ? V3(way.linear() * b) : V3(way.linear().transpose() * a);
    angle = dof == 0 ? std::atan2(b.cross(to).dot(a), b.dot(to)) : -std::atan2(a.cross(to).dot(b), a.dot(to));
  }
  return Around(angle, expected);
}

double Joint::Velocity(std::size_t dof) const {
  const V3 axis = WorldAxis(dof);
  if (kind == Kind::Slider) {
    const V3 at = ChildFrame().translation();
    return (child->LinearVelocity(at) - (parent ? parent->LinearVelocity(at) : V3(V3::Zero()))).dot(axis);
  }
  return (child->AngularVelocity() - (parent ? parent->AngularVelocity() : V3(V3::Zero()))).dot(axis);
}

void Joint::After(double step) {
  if (!constraint) return;
  for (std::size_t i = 0; i < axes.size(); ++i) {
    auto &a = axes[i];
    const double v = Velocity(i);
    a.acceleration = (v - a.velocity) / step;
    a.velocity = v;
    a.position = Position(i, a.position + v * step);
    a.force = 0;  // as Gazebo wants it: a force is for one step
  }
}

std::vector<Rigid *> Joint::Beyond() const {
  std::vector<Rigid *> all{child};
  std::set<Rigid *> seen{child, parent};
  for (std::size_t i = 0; i < all.size(); ++i)
    for (auto *j : all[i]->joints)
      if (j != this)
        for (auto *r : {j->parent, j->child})
          if (r && !r->fixed && seen.insert(r).second) all.push_back(r);
  return all;
}

void Joint::SetPosition(std::size_t dof, double value) {
  auto &a = axes[dof];
  if (constraint && !child->fixed) {
    const V3 axis = WorldAxis(dof), at = ChildFrame().translation();
    const double by = value - a.position;
    Iso move = Iso::Identity();
    if (kind == Kind::Slider) move.translation() = axis * by;
    else move = Eigen::Translation3d(at) * Eigen::AngleAxisd(by, axis) * Eigen::Translation3d(-at);
    for (auto *r : Beyond()) r->Move(move);
    constraint->ResetWarmStart();
  }
  a.position = value;
}

void Joint::SetVelocity(std::size_t dof, double value) {
  auto &a = axes[dof];
  if (constraint && !child->fixed) {
    const V3 by = WorldAxis(dof) * (value - Velocity(dof)), at = ChildFrame().translation();
    for (auto *r : Beyond()) {
      const V3 v = r->LinearVelocity(r->Centre()), w = r->AngularVelocity();
      if (kind == Kind::Slider) r->SetVelocity(v + by, w);
      else r->SetVelocity(v + by.cross(r->Centre() - at), w + by);
    }
  }
  a.velocity = value;
}

void Joint::Wrench(V3 &force, V3 &torque) const {
  force = torque = V3::Zero();
  if (!constraint) return;
  const auto turn = ChildFrame().linear().transpose();
  if (kind == Kind::Fixed) {
    const auto &c = static_cast<const JPH::FixedConstraint &>(*constraint);
    force = vec(c.GetTotalLambdaPosition()), torque = vec(c.GetTotalLambdaRotation());
  } else if (kind == Kind::Hinge) {
    const auto &c = static_cast<const JPH::HingeConstraint &>(*constraint);
    const auto a = vec(WorldAxis(0)), b = child->body->GetRotation() * c.GetLocalSpaceHingeAxis2(), across = b.GetNormalizedPerpendicular();
    const auto turned = c.GetTotalLambdaRotation();
    force = vec(c.GetTotalLambdaPosition());
    torque = vec(across.Cross(a) * turned[0] + b.Cross(across).Cross(a) * turned[1] + a * (c.GetTotalLambdaRotationLimits() + c.GetTotalLambdaMotor()));
  } else if (kind == Kind::Slider) {
    const auto &c = static_cast<const JPH::SliderConstraint &>(*constraint);
    const Eigen::Matrix3d frame = ParentFrame().linear();
    const V3 a = frame * axes[0].axis, n = frame * Across(axes[0].axis);
    const auto across = c.GetTotalLambdaPosition();
    force = n * across[0] + a.cross(n) * across[1] + a * (c.GetTotalLambdaPositionLimits() + c.GetTotalLambdaMotor());
    torque = vec(c.GetTotalLambdaRotation());
  } else if (kind == Kind::Ball) {
    force = vec(static_cast<const JPH::PointConstraint &>(*constraint).GetTotalLambdaPosition());
  } else {
    force = vec(static_cast<const JPH::SixDOFConstraint &>(*constraint).GetTotalLambdaPosition());
  }
  force /= dt, torque /= dt;
  for (std::size_t i = 0; i < axes.size(); ++i) (kind == Kind::Slider ? force : torque) += WorldAxis(i) * axes[i].applied;
  force = turn * force, torque = turn * torque;
}
}  // namespace robosim::jolt

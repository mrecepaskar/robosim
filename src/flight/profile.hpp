// The forces on a slice of a wing or tail in the air that this slice feels, at every angle: attached, stalled, sideways
// and backwards; and how they follow when that air changes quickly. No Gazebo in here. SI units.
//
//   attached   a straight line that bends over at the highest lift, drag that grows with the lift that is lost
//   stalled    a flat plate: S. F. Hoerner, "Fluid-Dynamic Drag", 1965; for wings of finite length C. Lindenburg, ECN-C--03-025, 2003
//   in time    the flow leaves and comes back late (M. Goman, A. Khrabrov, Journal of Aircraft 31, 1994); the lift follows a new
//              angle late (R. T. Jones, NACA report 681, 1940)
//   a flap     thin airfoil theory, and what is left of it in real air (W. Khan, M. Nahon, 2015)
#pragma once

#include "propeller.hpp"

namespace robosim::flight {

struct Coefficients {
  double lift = 0, drag = 0, moment = 0;  // moment about the quarter chord, nose up
  double hinge = 0;                       // of a flap about its hinge, trailing edge down, by the flap's own chord
  double stalled = 0;                     // 0 to 1
};

struct Profile {
  double slope = 6.0;            // per rad, of the profile itself
  double zero_lift = -0.05;      // rad
  double highest = 1.3;          // where the lift bends over
  double lowest = -0.8;          // the same with air from above
  double stall = 0.26;           // rad, where the flow leaves at once
  double low_stall = -0.2;
  double again = 0.035;          // rad before that, where it comes back
  double drag = 0.012;           // at `reynolds`
  double reynolds = 200000;
  double lift_drag = 0.0035;     // times lift squared
  double lost_drag = 0.07;       // times the lift that is missing from the straight line
  double moment = -0.04;
  double ratio = 6;              // span by chord of the whole surface, for the drag across the air

  /// What a flap does to the angle, and to the moment.
  struct Flap {
    double shift = 0, moment = 0;
  };
  static Flap Move(double deflection, double share) {
    if (share <= 0 || deflection == 0) return {};
    const double theta = std::acos(std::clamp(2 * share - 1, -1.0, 1.0));
    const double tau = 1 - (theta - std::sin(theta)) / kPi;
    const double eta = std::clamp(0.80 - 0.45 * (std::fabs(deflection) - 0.17), 0.35, 0.80);
    return {tau * eta * deflection, -0.5 * std::sin(theta) * (1 - std::cos(theta)) * eta * deflection};
  }

  /// The share of the slice whose flow has left in steady air; it depends on whether it had left before.
  double Left(double alpha, double shift, double before) const {
    const auto step = [](double x) { return 1 / (1 + std::exp(-std::clamp(x / 0.010, -50.0, 50.0))); };
    const double back = again * std::clamp(before, 0.0, 1.0);
    return std::max(step(alpha - (stall - 0.4 * shift - back)), step(low_stall - 0.4 * shift + back - alpha));
  }

  /// alpha: rad, -pi to pi; circulating: the angle that the lift has followed so far; left: 0 to 1; speed by chord by viscosity.
  Coefficients At(double alpha, double circulating, double left, double deflection, double share, double number) const {
    const Flap flap = Move(deflection, share);
    Coefficients c;
    c.stalled = left;
    // Attached.
    const double line = slope * (circulating - zero_lift + flap.shift);
    const double limit = line > 0 ? highest + 0.5 * std::max(slope * flap.shift, 0.0) : -lowest + 0.5 * std::max(-slope * flap.shift, 0.0);
    const double part = line / limit, cube = part * part * part;
    const double lift = line / std::sqrt(std::cbrt(1 + cube * cube));
    const double friction = drag * std::pow(std::clamp(number, 2e4, 3e6) / reynolds, -0.35);
    const double turned = share > 0 ? std::sin(deflection) : 0, wake = 0.9 * share * turned * turned;
    const double attached = friction + lift_drag * lift * lift + lost_drag * std::fabs(line - lift);
    // As the lift bends over, its centre moves back to the quarter chord, and beyond it once the flow has left.
    const double bent = std::clamp(1 - lift / (std::fabs(line) > 1e-9 ? line : 1), 0.0, 1.0);
    const double steady = moment * (1 - std::min(2.5 * bent, 0.7)) + flap.moment;
    if (left < 1e-9) {  // nothing has stalled
      c.lift = lift, c.drag = attached + wake, c.moment = steady;
      if (share > 0) c.hinge = -0.65 * deflection - 0.06 * lift;
      return c;
    }
    // A plate.
    const double plate = alpha + 0.5 * flap.shift, s = std::sin(plate), size = std::fabs(s);
    const double across = 1.98 - 0.81 * (1 - std::exp(-20 / std::max(ratio, 0.5)));
    const double normal = (size > 1e-6 ? s / (0.222 * size + 0.283) : 0) * (1 - (1 - across / 1.98) * s * s);
    const double angle = std::fabs(plate) / (kPi / 2);
    const double arm = 0.25 * (angle < 1 ? std::pow(angle, 0.35) : angle);
    c.lift = (1 - left) * lift + left * (normal * std::cos(plate) - 0.02 * std::cos(plate) * s);
    c.drag = (1 - left) * attached + left * (normal * s + 0.02 * std::pow(std::cos(plate), 2)) + wake;
    c.moment = (1 - left) * steady - left * normal * arm;
    if (share > 0) c.hinge = -0.65 * deflection - (1 - left) * 0.06 * lift - left * 0.25 * normal;
    return c;
  }
};

/// What a slice remembers of the air it was in.
struct Memory {
  double left = 0;       // the share whose flow has left
  double angle = 0;      // of the last step, with the flap
  double behind = 0;     // how far the lift lags behind that angle
  bool started = false;

  /// Returns the angle that the lift follows. speed: m/s along the slice's plane.
  double Step(const Profile &profile, double alpha, double shift, double speed, double chord, double dt) {
    if (!started) angle = alpha + shift, left = profile.Left(alpha, shift, 0), started = true;
    double change = alpha + shift - angle;
    if (change > kPi) change -= 2 * kPi;
    if (change < -kPi) change += 2 * kPi;
    angle = alpha + shift;
    const double passed = speed * dt / chord;  // chords
    behind = std::clamp(behind * std::exp(-0.4 * passed) + 0.4 * std::clamp(change, -0.3, 0.3), -0.3, 0.3);
    // Quick changes shift the stall by at most a few degrees.
    const double early = std::clamp(4.5 * change / std::max(passed, 1e-6), -0.12, 0.12);
    left += (profile.Left(alpha - early, shift, left) - left) * (1 - std::exp(-passed / 0.52));
    return alpha - behind;
  }
};

/// A long body in slanting air turns further away from it (M. M. Munk, NACA report 184, 1924). What is left of
/// it in real air, at the length of such bodies: nine tenths, and nothing once the air comes from the side.
/// Any vector with X(), Y(), Z(): x forwards, y left, z up; `through`: how the body moves through the air.
template <class Vector>
Vector BodyMoment(double volume, const Vector &through, double density) {
  const double k = 0.9 * density * volume * std::max(through.X(), 0.0);
  return Vector{0.0, k * through.Z(), -k * through.Y()};
}

/// Density of the standard atmosphere at a height above the sea, in kg/m3.
inline double AirDensity(double height) { return 1.225 * std::pow(std::max(1 - 2.25577e-5 * height, 0.1), 4.2559); }

}  // namespace robosim::flight

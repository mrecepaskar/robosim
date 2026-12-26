// The forces on a wing or tail, cut into strips that each see their own air: turning, rolling,
// side slip, propeller wash and stall come out of that. No Gazebo in here. SI units.
// After W. Khan, M. Nahon, "Real-time modeling of agile fixed-wing UAV aerodynamics", 2015.
#pragma once

#include "propeller.hpp"

namespace robosim::flight {

struct Coefficients {
  double lift = 0, drag = 0, moment = 0;  // moment about the quarter chord, nose up
};

struct Section {
  double aspect_ratio = 6;       // of the whole wing
  double zero_lift = -0.05;      // rad
  double stall = 0.26;           // rad
  double drag = 0.012;           // of the profile, attached
  double moment = -0.04;         // of the profile
  double efficiency = 0.85;      // of the lift along the span
  double camber_drag = 0.008;    // times lift squared

  double Slope() const { return 2 * kPi * aspect_ratio / (aspect_ratio + 2 * (aspect_ratio + 4) / (aspect_ratio + 2)); }

  /// alpha: rad; deflection: rad, trailing edge down; share: control chord by chord.
  Coefficients At(double alpha, double deflection = 0, double share = 0) const {
    // Thin airfoil theory for a flap, and what is left of it in real air at large angles.
    double shift = 0, flap_moment = 0;
    if (share > 0 && deflection != 0) {
      const double theta = std::acos(std::clamp(2 * share - 1, -1.0, 1.0));
      const double tau = 1 - (theta - std::sin(theta)) / kPi;
      const double eta = std::clamp(0.80 - 0.45 * (std::fabs(deflection) - 0.17), 0.35, 0.80);
      shift = tau * eta * deflection;
      flap_moment = -0.5 * std::sin(theta) * (1 - std::cos(theta)) * eta * deflection;
    }
    const double from_zero = alpha - zero_lift + shift;
    // Backwards and sideways air see a flat plate; so does a wing beyond its stall.
    // A lowered flap stalls at a smaller angle, but with more lift.
    const double high = stall - 0.4 * shift, low = -stall - 0.4 * shift;
    const auto step = [](double x) { return 1 / (1 + std::exp(-x / 0.022)); };
    const double stalled = std::clamp(step(alpha - high) + step(low - alpha), 0.0, 1.0);
    const double attached = Slope() * from_zero;
    const double plate = alpha + 0.5 * shift;
    Coefficients c;
    const double induced = attached * attached / (kPi * efficiency * aspect_ratio);
    c.lift = (1 - stalled) * attached + stalled * 0.95 * std::sin(2 * plate);
    c.drag = drag + (1 - stalled) * (induced + camber_drag * attached * attached) + stalled * 1.8 * std::pow(std::sin(plate), 2) +
             0.9 * share * std::pow(std::sin(deflection), 2);
    c.moment = (1 - stalled) * (moment + flap_moment) - stalled * 0.45 * std::sin(plate) * std::fabs(std::sin(plate));
    return c;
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

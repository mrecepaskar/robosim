// The thrust and torque of a propeller, from its shape (blade element and momentum theory),
// and an electric motor that turns it. No Gazebo in here. SI units, angles in radians.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace robosim::flight {

inline constexpr double kPi = 3.14159265358979323846;

/// The part of a wing's share of stalled flow: 0 attached, 1 like a flat plate.
inline double Stalled(double alpha, double limit, double width = 0.05) {
  const auto step = [&](double x) { return 1 / (1 + std::exp(-x / width)); };
  return std::clamp(step(alpha - limit) + step(-alpha - limit), 0.0, 1.0);
}

struct PropellerLoad {
  double thrust = 0;   // N, forwards
  double torque = 0;   // Nm that the shaft must give
  double induced = 0;  // m/s, speed that the disk adds to the air
};

struct Propeller {
  double diameter = 0.254, pitch = 0.127;
  int blades = 2;
  double chord = 1;  // times the chord of a common model propeller

  /// speed: rad/s; axial: m/s of the air into the disk from the front.
  PropellerLoad Load(double speed, double axial, double density) const {
    // The profile below is fitted to the measured 10x5 and 10x7 of that series (tests/flight_test.cpp).
    // Chord by radius from r/R 0.15 to 1, steps of 0.05: APC "thin electric" 10x5, measured by UIUC.
    static constexpr std::array<double, 18> kChord = {.130, .149, .173, .189, .197, .201, .200, .194, .186,
                                                      .174, .160, .145, .128, .112, .096, .081, .061, .041};
    const double radius = diameter / 2;
    PropellerLoad out;
    if (speed < 1 || radius <= 0) return out;
    constexpr int kParts = 14;
    double flow = 0, area = 0;
    for (int i = 0; i < kParts; ++i) {
      const double x = 0.15 + 0.85 * (i + 0.5) / kParts, r = x * radius, dr = 0.85 * radius / kParts;
      const double at = (x - 0.15) / 0.05;
      const int k = std::min(int(at), 16);
      const double c = chord * radius * (kChord[k] + (at - k) * (kChord[k + 1] - kChord[k]));
      const double twist = std::atan(pitch / (2 * kPi * r)) + 0.02;
      const double ring = 2 * kPi * r * dr;
      // The induced speed at which the lift of the blades equals the push of the air.
      double lift = 0, drag = 0, phi = 0;
      const auto rest = [&](double v) {
        const double through = axial + v, around = speed * r;
        const double w2 = through * through + around * around;
        phi = std::atan2(through, around);
        const double alpha = twist - phi, stalled = Stalled(alpha, 0.24, 0.03);
        const double cl = (1 - stalled) * 6.0 * (alpha + 0.05) + stalled * std::sin(2 * alpha);
        const double cd = 0.035 + 0.2 * (1 - stalled) * std::pow(alpha - 0.03, 2) + stalled * 2 * std::pow(std::sin(alpha), 2);
        const double q = 0.5 * density * w2 * blades * c * dr;
        lift = q * cl, drag = q * cd;
        const double f = blades / 2.0 * (1 - x) / std::max(x * std::fabs(std::sin(phi)), 1e-4);
        const double loss = std::max(2 / kPi * std::acos(std::exp(-f)), 0.05);
        return lift * std::cos(phi) - drag * std::sin(phi) - 2 * density * ring * loss * std::fabs(through) * v;
      };
      double low = -0.5 * std::fabs(axial) - 5, high = speed * radius * 0.5 + 5;
      for (int n = 0; n < 24; ++n) (rest((low + high) / 2) > 0 ? low : high) = (low + high) / 2;
      const double v = (low + high) / 2;
      rest(v);
      out.thrust += lift * std::cos(phi) - drag * std::sin(phi);
      out.torque += (lift * std::sin(phi) + drag * std::cos(phi)) * r;
      flow += v * ring, area += ring;
    }
    out.induced = flow / area;
    return out;
  }
};

/// A brushless motor on a battery, with a speed controller.
struct Motor {
  double kv = 900;           // rpm per volt
  double resistance = 0.05;  // ohm, with that of the battery and the wires
  double idle_current = 0.8;
  double battery = 14.8;     // volt
  double inertia = 6e-5;     // kg m2 of motor and propeller
  double speed = 0, current = 0, torque = 0;

  /// throttle from 0 to 1; load: the torque of the propeller.
  void Step(double throttle, double load, double dt) {
    const double constant = 60 / (2 * kPi * kv);  // Nm per ampere = volt per rad/s
    current = std::max((std::clamp(throttle, 0.0, 1.0) * battery - speed * constant) / resistance, 0.0);
    torque = std::max(current - idle_current, 0.0) * constant;
    // The current falls with the speed: solved for the end of the step, so that any step is stable.
    const double slope = current > idle_current ? constant * constant / resistance : 0;
    const double drag = speed > 0 ? idle_current * constant * (current > 0 ? 0 : 1) : 0;
    speed = std::max(speed + (torque - load - drag) * dt / (inertia + slope * dt), 0.0);
  }
};

}  // namespace robosim::flight

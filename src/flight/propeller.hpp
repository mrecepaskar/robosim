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
  // 1 / (1 + exp((limit - alpha) / width)) and the same for -alpha, with one exponential
  const double there = std::exp(std::min(std::fabs(alpha) / width, 300.0)), edge = std::exp(std::min(limit / width, 300.0));
  return std::min(there / (there + edge) + 1 / (1 + there * edge), 1.0);
}

/// Where a function goes from above to below zero between two places: T. R. Chandrupatla, Advances in Engineering Software 28, 1997.
/// Halves the way where the function is bent, and else follows it: a third of the steps of halving alone.
template <class Function>
double Balance(const Function &rest, double low, double high) {
  double a = high, b = low, c = high, fa = rest(a), fb = rest(b), fc = fa, t = 0.5;
  if (fb == 0) fb = rest(b += 1e-3 * (a - b));  // air that stands still at the blade balances too, but not for long
  if (fb <= 0) return low;                      // as halving would end
  if (fa > 0) return high;
  for (int n = 0; n < 40; ++n) {
    const double x = a + t * (b - a), fx = rest(x);
    if ((fx > 0) == (fa > 0)) c = a, fc = fa;
    else c = b, b = a, fc = fb, fb = fa;
    a = x, fa = fx;
    const double best = std::fabs(fa) < std::fabs(fb) ? a : b, most = 1e-4 / std::fabs(b - c);
    if (most > 0.5 || fa == 0) return best;
    const double xi = (a - b) / (c - b), phi = (fa - fb) / (fc - fb);
    const bool smooth = phi * phi < xi && (1 - phi) * (1 - phi) < 1 - xi;
    t = smooth ? fa / (fb - fa) * fc / (fb - fc) + (c - a) / (b - a) * fa / (fc - fa) * fb / (fc - fb) : 0.5;
    t = std::clamp(t, most, 1 - most);
  }
  return a;
}

struct PropellerLoad {
  double thrust = 0;   // N, forwards
  double torque = 0;   // Nm that the shaft must give
  double induced = 0;  // m/s, speed that the disk adds to the air
  // Air from the side, or a hub that pitches and yaws, loads one half of the disk more than the other:
  // forces and moments on the hub along y (left) and z (up), with x forwards.
  double side[2] = {0, 0}, bend[2] = {0, 0};
};

struct Propeller {
  double diameter = 0.254, pitch = 0.127;
  int blades = 2;
  double chord = 1;  // times the chord of a common model propeller

  /// speed: rad/s; axial: m/s of the air into the disk from the front.
  PropellerLoad Load(double speed, double axial, double density) const { return Load(speed, axial, 0, 0, 0, 0, 1, density); }

  /// The hub moves through the air with `axial` forwards, `left` and `up` (m/s) and turns with `pitch_rate` about y and
  /// `yaw_rate` about z (rad/s); turn: 1 clockwise seen from behind, -1 against it.
  PropellerLoad Load(double speed, double axial, double left, double up, double pitch_rate, double yaw_rate, double turn, double density) const {
    // The profile below is fitted to the measured 10x5 and 10x7 of that series (tests/flight_test.cpp).
    // Chord by radius from r/R 0.15 to 1, steps of 0.05: APC "thin electric" 10x5, measured by UIUC.
    static constexpr std::array<double, 18> kChord = {.130, .149, .173, .189, .197, .201, .200, .194, .186,
                                                      .174, .160, .145, .128, .112, .096, .081, .061, .041};
    const double radius = diameter / 2;
    PropellerLoad out;
    if (radius <= 0 || (speed < 1 && std::fabs(axial) < 1)) return out;
    constexpr int kParts = 14, kAround = 8;
    const double aside = std::hypot(left, up), rates = std::hypot(pitch_rate, yaw_rate);
    const bool slanting = aside > 0.02 * speed * radius || aside > 0.5 || rates > 0.05;
    double flow = 0, area = 0;
    for (int i = 0; i < kParts; ++i) {
      const double x = 0.15 + 0.85 * (i + 0.5) / kParts, r = x * radius, dr = 0.85 * radius / kParts;
      const double at = (x - 0.15) / 0.05;
      const int k = std::min(int(at), 16);
      const double c = chord * radius * (kChord[k] + (at - k) * (kChord[k + 1] - kChord[k]));
      const double twist = std::atan(pitch / (2 * kPi * r)) + 0.02;
      const double ring = 2 * kPi * r * dr;
      const double load = 0.5 * density * blades * c * dr;
      double lift = 0, drag = 0, sine = 0, cosine = 1;  // of the angle at which the air comes
      const auto blade = [&](double through, double around) {
        const double w2 = through * through + around * around, w = std::sqrt(w2);
        sine = w > 0 ? through / w : 0, cosine = w > 0 ? around / w : 1;
        const double alpha = twist - std::atan2(through, around), stalled = Stalled(alpha, 0.24, 0.03), s = std::sin(alpha);
        const double cl = (1 - stalled) * 6.0 * (alpha + 0.05) + stalled * 2 * s * std::cos(alpha);
        const double cd = 0.035 + 0.2 * (1 - stalled) * (alpha - 0.03) * (alpha - 0.03) + stalled * 2 * s * s;
        lift = load * w2 * cl, drag = load * w2 * cd;
      };
      // The induced speed at which the lift of the blades equals the push of the air.
      const auto rest = [&](double v) {
        const double through = axial + v;
        blade(through, speed * r);
        const double f = blades / 2.0 * (1 - x) / std::max(x * std::fabs(sine), 1e-4);
        const double loss = std::max(2 / kPi * std::acos(std::exp(-f)), 0.05);
        return lift * cosine - drag * sine - 2 * density * ring * loss * std::sqrt(through * through + aside * aside) * v;
      };
      const double v = Balance(rest, -0.5 * std::fabs(axial) - 5, speed * radius * 0.5 + 5);
      rest(v);
      flow += v * ring, area += ring;
      if (!slanting) {
        out.thrust += lift * cosine - drag * sine;
        out.torque += (lift * sine + drag * cosine) * r;
        continue;
      }
      // Around the circle: the blade at y = r cos a, z = r sin a moves along turn * (-sin a, cos a).
      for (int j = 0; j < kAround; ++j) {
        const double a = 2 * kPi * (j + 0.5) / kAround, y = std::cos(a), z = std::sin(a);
        blade(axial + v + pitch_rate * r * z - yaw_rate * r * y, speed * r + turn * (-left * z + up * y));
        const double push = (lift * cosine - drag * sine) / kAround, hold = (lift * sine + drag * cosine) / kAround;
        out.thrust += push, out.torque += hold * r;
        out.side[0] += turn * hold * z, out.side[1] -= turn * hold * y;
        out.bend[0] += r * z * push, out.bend[1] -= r * y * push;
      }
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
  double ramp = 0.1;         // s that the speed controller takes from nothing to full
  double most_current = 1e9; // A that it lets through
  double speed = 0, current = 0, torque = 0, share = 0;  // share: of the voltage that reaches the motor

  /// throttle from 0 to 1; load: the torque of the propeller.
  void Step(double throttle, double load, double dt) {
    const double constant = 60 / (2 * kPi * kv);  // Nm per ampere = volt per rad/s
    throttle = std::clamp(throttle, 0.0, 1.0);
    share = throttle > share && ramp > 0 ? std::min(throttle, std::max(share, battery > 0 ? std::min(speed * constant / battery, 1.0) : 0) + dt / ramp) : throttle;
    const double wanted = (share * battery - speed * constant) / resistance;
    current = std::clamp(wanted, 0.0, most_current);
    torque = std::max(current - idle_current, 0.0) * constant;
    // The current falls with the speed: solved for the end of the step, so that any step is stable.
    const double slope = current > idle_current && wanted < most_current ? constant * constant / resistance : 0;
    const double drag = current > 0 ? 0 : idle_current * constant;  // wind has to turn it against this
    speed = std::max(speed + (torque - load - drag) * dt / (inertia + slope * dt), 0.0);
  }
};

}  // namespace robosim::flight

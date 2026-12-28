// The wind as a field in space and time. Whoever feels it (propellers, wings, a pitot tube, rain) asks for the
// velocity of the air at its own place, so two ends of a vehicle feel the same gust at slightly different times.
//
//   mean wind       at the reference height: constant, or a recording that starts again at its end; plus single gusts
//   with height     the logarithmic profile over ground of a given roughness
//   turbulence      waves after the von Karman spectrum, with the strengths and lengths that MIL-F-8785C gives for low
//                   heights, carried along by the mean wind (Taylor's frozen turbulence)
//
// The core moves WindNow on in every step and hangs it on Gazebo's wind entity; the systems of the models are other
// libraries and read it there. The waves come from the seed alone, so all of them see the same air.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <istream>
#include <ostream>
#include <random>
#include <vector>

#include <gz/math/Vector3.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/components/Component.hh>
#include <gz/sim/components/Factory.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/Wind.hh>

namespace robosim {

struct WindNow {
  bool on = false;
  gz::math::Vector3d mean;    // m/s, world frame, at `height`, with the gust of the moment
  gz::math::Vector3d drift;   // how far the mean wind has come so far, metres
  double height = 10, roughness = 0.03;
  double strength = 0;        // of the turbulence: the wind 6 m above the ground times the wanted share, m/s
  double along = 0;           // the direction the waves are laid out for, radians from x
  double filled = 0;          // seconds between the points of a recording: slower waves are in it already
  uint32_t seed = 1;
};
// Gazebo hands components to other programs as text; this one stays here.
inline std::ostream &operator<<(std::ostream &out, const WindNow &) { return out; }
inline std::istream &operator>>(std::istream &in, WindNow &) { return in; }
using WindNowComponent = gz::sim::components::Component<WindNow, class WindNowTag>;
GZ_SIM_REGISTER_COMPONENT("robosim.WindNow", WindNowComponent)

/// How much faster or slower than at the reference height it blows at height z.
inline double WindProfile(double z, double height, double roughness) {
  return std::log((std::clamp(z, 0.0, 300.0) + roughness) / roughness) / std::log((height + roughness) / roughness);
}

/// Waves whose cosines are added up eight at a time.
struct Waves {
  static constexpr int kCount = 48;
  alignas(64) double k[3][kCount], phase[kCount], size[kCount];
};

/// The sum of size * cos(k * place + phase), to 1e-9 of the size. A wing asks for it at each of its slices in every step.
__attribute__((target_clones("arch=x86-64-v4", "arch=haswell", "default"), unused)) static double Sum(const Waves &w, double x, double y, double z) {
  using Eight = double __attribute__((vector_size(64)));
  using Bits = long long __attribute__((vector_size(64)));
  constexpr double kTurn = 2 * M_PI, kRound = 6755399441055744.0;  // adding 1.5 * 2^52 leaves no digits after the point
  Eight sum = {};
  for (int i = 0; i < Waves::kCount; i += 8) {
    Eight k[3], phase, size;
    for (int axis = 0; axis < 3; ++axis) __builtin_memcpy(&k[axis], &w.k[axis][i], sizeof(Eight));
    __builtin_memcpy(&phase, &w.phase[i], sizeof(Eight)), __builtin_memcpy(&size, &w.size[i], sizeof(Eight));
    Eight turns = (k[0] * x + k[1] * y + k[2] * z + phase) * (1 / kTurn);
    turns -= (turns + kRound) - kRound;  // -0.5 to 0.5
    const Eight far = (Eight)((Bits)turns & 0x7fffffffffffffffLL);
    const Eight a = (0.25 - far) * kTurn, b = a * a;  // cos(turns) = sin(a), a from -pi/2 to pi/2
    sum += size * a * (1 + b * (-1.0 / 6 + b * (1.0 / 120 + b * (-1.0 / 5040 + b * (1.0 / 362880 + b * (-1.0 / 39916800 + b * (1.0 / 6227020800)))))));
  }
  double all = 0;
  for (int i = 0; i < 8; ++i) all += sum[i];
  return all;
}

class WindField {
 public:
  /// The velocity of the air at a place, world frame.
  gz::math::Vector3d At(const WindNow &now, const gz::math::Vector3d &p) {
    if (!now.on) return {};
    return now.mean * WindProfile(p.Z(), now.height, now.roughness) + Turbulence(now, p);
  }

  gz::math::Vector3d Turbulence(const WindNow &now, const gz::math::Vector3d &p) {
    if (now.strength <= 0) return {};
    if (waves_.empty() || seed_ != now.seed) Make(now.seed);
    // Low heights have small eddies, so there are layers of waves; between two of them their squares are mixed.
    const double z = std::clamp(p.Z(), kLayers.front(), kLayers.back());
    size_t low = 0;
    while (low + 2 < kLayers.size() && z > kLayers[low + 1]) ++low;
    const double part = std::log(z / kLayers[low]) / std::log(kLayers[low + 1] / kLayers[low]);
    const double c = std::cos(now.along), s = std::sin(now.along), speed = std::hypot(now.mean.X(), now.mean.Y());
    const gz::math::Vector3d moved = p - now.drift, q(c * moved.X() + s * moved.Y(), -s * moved.X() + c * moved.Y(), p.Z());
    double out[3] = {};
    for (const size_t layer : {low, low + 1}) {
      const double weight = std::sqrt(layer == low ? 1 - part : part);
      if (weight < 1e-6) continue;
      for (int axis = 0; axis < 3; ++axis) {
        const double sum = Sum(Seen(now, speed)[layer][axis], q.X(), q.Y(), q.Z());
        out[axis] += weight * sum;
      }
    }
    // MIL-F-8785C, below 1000 feet: 0.1 of the wind at 20 feet up and down, more along and across.
    const double down = 0.1 * now.strength, flat = down / std::pow(0.177 + 0.000823 * z * 3.281, 0.4);
    const double u = flat * out[0], v = flat * out[1];
    // Close to the ground the air cannot go up or down.
    return {c * u - s * v, s * u + c * v, down * out[2] * std::clamp(p.Z() / kLayers.front(), 0.0, 1.0)};
  }

 private:
  using All = std::vector<std::array<Waves, 3>>;

  /// The waves without those that the recording of the wind could see: they are in it already.
  const All &Seen(const WindNow &now, double speed) {
    if (now.filled <= 0) return waves_;
    if (left_.empty() || left_speed_ != speed || left_filled_ != now.filled) {
      left_ = waves_, left_speed_ = speed, left_filled_ = now.filled;
      for (auto &layer : left_)
        for (Waves &w : layer)
          for (int i = 0; i < Waves::kCount; ++i) w.size[i] *= std::clamp(2 * w.k[0][i] * speed * now.filled / M_PI - 1, 0.0, 1.0);
    }
    return left_;
  }
  static constexpr std::array<double, 5> kLayers{3, 10, 30, 100, 300};

  void Make(uint32_t seed) {
    seed_ = seed;
    waves_.assign(kLayers.size(), {}), left_.clear();
    // Numbers of our own making, so that every library and compiler gets the same.
    std::mt19937 random(seed * 7919u + 17u);
    const auto uniform = [&] { return (random() + 0.5) / 4294967296.0; };
    const auto normal = [&] { return std::sqrt(-2 * std::log(uniform())) * std::cos(2 * M_PI * uniform()); };
    constexpr int kWaves = Waves::kCount;
    for (size_t layer = 0; layer < kLayers.size(); ++layer)
      for (int axis = 0; axis < 3; ++axis) {
        const double feet = kLayers[layer] * 3.281;
        const double length = axis == 2 ? kLayers[layer] : kLayers[layer] / std::pow(0.177 + 0.000823 * feet, 1.2);
        const double first = 0.03 / length, last = std::max(100 / length, 6.0), ratio = std::pow(last / first, 1.0 / kWaves);
        double total = 0;
        for (int i = 0; i < kWaves; ++i) {
          const double from = first * std::pow(ratio, i), to = from * ratio, k = from * std::pow(ratio, uniform());
          const double x = std::pow(1.339 * length * k, 2);
          const double power = axis == 0 ? std::pow(1 + x, -5.0 / 6) : 0.5 * (1 + 8.0 / 3 * x) * std::pow(1 + x, -11.0 / 6);
          Waves &w = waves_[layer][axis];
          // Eddies are about as wide as they are long, and none is much wider than the length above.
          const double wide = 0.7 * std::hypot(k, 1.3 / length);
          w.k[0][i] = k, w.k[1][i] = wide * normal(), w.k[2][i] = axis == 2 ? 0.5 * wide * normal() : wide * normal();
          w.phase[i] = 2 * M_PI * uniform(), w.size[i] = std::sqrt(2 * power * (to - from));
          total += w.size[i] * w.size[i] / 2;
        }
        for (double &size : waves_[layer][axis].size) size /= std::sqrt(total);
      }
  }

  uint32_t seed_ = 0;
  All waves_, left_;
  double left_speed_ = 0, left_filled_ = 0;
};

/// The air as a system of Gazebo finds it: our field, or else the one wind of the world.
class AirAround {
 public:
  gz::math::Vector3d At(const gz::sim::EntityComponentManager &ecm, const gz::math::Vector3d &place) {
    if (entity_ == gz::sim::kNullEntity || !ecm.HasEntity(entity_)) entity_ = ecm.EntityByComponents(gz::sim::components::Wind());
    if (entity_ == gz::sim::kNullEntity) return {};
    if (const auto now = ecm.Component<WindNowComponent>(entity_); now && now->Data().on) return field_.At(now->Data(), place);
    const auto all = ecm.Component<gz::sim::components::WorldLinearVelocity>(entity_);
    return all ? all->Data() : gz::math::Vector3d::Zero;
  }

  /// The wind of this step when it is not the same everywhere; off when one At() speaks for all places near it.
  WindNow Now(const gz::sim::EntityComponentManager &ecm) const {
    if (entity_ == gz::sim::kNullEntity) return {};
    const auto now = ecm.Component<WindNowComponent>(entity_);
    return now ? now->Data() : WindNow{};
  }
  /// For whoever asks at many places in one step.
  gz::math::Vector3d At(const WindNow &now, const gz::math::Vector3d &place) { return field_.At(now, place); }

 private:
  gz::sim::Entity entity_ = gz::sim::kNullEntity;
  WindField field_;
};

}  // namespace robosim

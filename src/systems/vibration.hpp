// What an IMU feels of the propellers: blades are never quite balanced, and each one beats the air.
// Gazebo's motors run smoothly, so its accelerometers read some hundred times less noise in flight than real ones. The strength
// is that of real X500 quadcopters in their PX4 logs (docs/realism.md); it grows with the square of the propeller's speed.
#pragma once

#include <cmath>
#include <cstdlib>
#include <regex>
#include <string>
#include <vector>

#include <gz/math/Rand.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/plugin_v.pb.h>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/SystemPluginInfo.hh>

#include "../errors.hpp"

namespace robosim {

class Vibration {
 public:
  /// strength: 1 is an ordinary, well built quadcopter; 0 none.
  explicit Vibration(double strength) : strength_(strength) {}

  static double Default() {
    const char *text = std::getenv("ROBOSIM_VIBRATION");
    return text ? std::max(0.0, std::atof(text)) : 1.0;
  }

  /// Acceleration (m/s2) and rate (rad/s) to add, in the frame of the sensor, after `passed` seconds.
  std::pair<gz::math::Vector3d, gz::math::Vector3d> Read(const gz::sim::EntityComponentManager &ecm, gz::sim::Entity sensor, double passed) {
    gz::math::Vector3d push, turn;
    if (strength_ <= 0) return {push, turn};
    // The systems of a model may come some steps after its sensors.
    if (rotors_.empty() && looked_ < 50) ++looked_, Find(ecm, sensor);
    double rough = 0;
    for (Rotor &r : rotors_) {
      const auto velocity = ecm.Component<gz::sim::components::JointVelocity>(r.joint);
      if (!velocity || velocity->Data().empty()) continue;
      const double speed = std::fabs(velocity->Data()[0]) * r.slowdown, part = std::pow(speed / r.fastest, 2) * StateOf(ecm, r.joint).vibration;
      // A real IMU measures some thousand times a second and hands on the mean. Taking single points of these waves would
      // turn them into slow ones, which fool an autopilot's height; so this is their mean over the time that passed.
      const double before = r.phase, moved = speed * passed;
      r.phase = std::fmod(r.phase + moved, 2 * M_PI);
      const auto mean = [&](double times, double shift) {
        const double half = times * moved / 2;
        return half < 1e-6 ? 0.0 : std::sin(half) / half * std::cos(times * before + shift + half);
      };
      push += part * r.balance * gz::math::Vector3d(1.5 * mean(1, 0), 1.5 * mean(1, -M_PI_2), 1.5 * mean(1, 1) + 1.5 * mean(2, r.balance));
      turn += part * r.balance * gz::math::Vector3d(0.045 * mean(1, -M_PI_2), 0.045 * mean(1, 0), 0.015 * mean(1, 1));
      rough += part * part;
    }
    // The part without a tone: turbulence at the blades, arms and screws. In real logs it grows with the frequency,
    // as the difference of random numbers does, over a small even floor.
    rough = std::sqrt(rough);
    const auto noise = [&](int k, double high, double even) {
      const double now = gz::math::Rand::DblNormal(0, 1), out = rough * (high * (now - last_[k]) * M_SQRT1_2 + even * gz::math::Rand::DblNormal(0, 1));
      last_[k] = now;
      return out;
    };
    if (rough > 0) {
      push += gz::math::Vector3d(noise(0, 2.4, 0.4), noise(1, 2.4, 0.4), noise(2, 3.0, 0.5));
      turn += gz::math::Vector3d(noise(3, 0.08, 0.01), noise(4, 0.08, 0.01), noise(5, 0.03, 0.004));
    }
    return {push * strength_, turn * strength_};
  }

 private:
  struct Rotor {
    gz::sim::Entity joint;
    double slowdown, fastest, balance, phase;
  };

  void Find(const gz::sim::EntityComponentManager &ecm, gz::sim::Entity sensor) {
    const auto model = gz::sim::topLevelModel(sensor, ecm);
    const auto systems = ecm.Component<gz::sim::components::SystemPluginInfo>(model);
    if (!systems) return;
    const auto number = [](const std::string &text, const char *name, double other) {
      std::smatch m;
      return std::regex_search(text, m, std::regex("<" + std::string(name) + "[^>]*>\\s*([-+.eE0-9]+)")) ? std::stod(m[1]) : other;
    };
    for (const auto &system : systems->Data().plugins()) {
      const std::string &xml = system.innerxml();
      const auto add = [&](const std::string &joint, double slowdown, double fastest) {
        const auto entity = gz::sim::Model(model).JointByName(ecm, joint);
        // The same imbalance in every run, another one for each propeller.
        const double k = double(rotors_.size());
        if (entity != gz::sim::kNullEntity && fastest > 0) rotors_.push_back({entity, slowdown, fastest, 0.7 + 0.6 * std::fmod(k * 0.618, 1.0), k});
      };
      std::smatch m;
      if (system.name().find("MulticopterMotorModel") != std::string::npos) {
        if (std::regex_search(xml, m, std::regex("<jointName[^>]*>\\s*([^<\\s]+)")))
          add(m[1], number(xml, "rotorVelocitySlowdownSim", 10), number(xml, "maxRotVelocity", 1000));
      } else if (system.name() == "robosim::Aircraft") {
        static const std::regex propeller("<propeller>[^]*?</propeller>"), joint("<joint[^>]*>\\s*([^<\\s]+)");
        for (std::sregex_iterator i(xml.begin(), xml.end(), propeller), end; i != end; ++i) {
          const std::string part = i->str();
          if (std::regex_search(part, m, joint)) add(m[1], std::max(number(part, "visual_slowdown", 10), 1.0), number(part, "kv", 700) * number(part, "battery_voltage", 14.8) * 2 * M_PI / 60);
        }
      }
    }
  }

  double strength_;
  int looked_ = 0;
  double last_[6] = {};
  std::vector<Rotor> rotors_;
};

}  // namespace robosim

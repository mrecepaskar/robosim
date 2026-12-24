// The propeller motors of a model, as its MulticopterMotorModel plugins describe them.
#pragma once

#include <cmath>
#include <cstdlib>
#include <string>
#include <vector>

#include <gz/msgs/plugin_v.pb.h>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/ChildLinkName.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointAxis.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/SystemPluginInfo.hh>

namespace robosim {

// The text of <NAME>...</NAME>.
inline std::string Inside(const std::string &xml, const std::string &name) {
  const size_t from = xml.find('<' + name);
  if (from == std::string::npos) return "";
  const size_t begin = xml.find('>', from), end = xml.find("</" + name, from);
  if (begin == std::string::npos || end == std::string::npos || end < begin) return "";
  std::string text = xml.substr(begin + 1, end - begin - 1);
  text.erase(0, text.find_first_not_of(" \t\r\n")), text.erase(text.find_last_not_of(" \t\r\n") + 1);
  return text;
}
inline double NumberIn(const std::string &xml, const std::string &name, double usual) {
  const std::string text = Inside(xml, name);
  char *end = nullptr;
  const double v = std::strtod(text.c_str(), &end);
  return text.empty() || end == text.c_str() ? usual : v;
}

struct Motor {
  gz::sim::Entity joint = gz::sim::kNullEntity, link = gz::sim::kNullEntity;  // the link turns
  gz::math::Vector3d axis = gz::math::Vector3d::UnitZ;
  double slowdown = 10;          // the joint turns so much slower than the real propeller
  double constant = 8.54858e-06; // N per (rad/s)^2
  double moment = 0.016;         // Nm per N
  double fastest = 838;          // rad/s
  double Speed(const gz::sim::EntityComponentManager &ecm) const {
    double speed = 0;
    if (const auto *v = ecm.Component<gz::sim::components::JointVelocity>(joint); v && !v->Data().empty()) speed = v->Data()[0];
    else if (const auto *c = ecm.Component<gz::sim::components::JointVelocityCmd>(joint); c && !c->Data().empty()) speed = c->Data()[0];
    return std::fabs(speed) * slowdown;
  }
  /// Watts at the shaft.
  double Power(double speed) const { return moment * constant * speed * speed * speed; }
};

/// Of one plugin of a model; without a joint when it is none for a motor.
inline Motor MotorOf(const gz::sim::EntityComponentManager &ecm, gz::sim::Entity model, const gz::msgs::Plugin &plugin) {
  using namespace gz::sim;
  Motor m;
  if (plugin.name().find("MulticopterMotorModel") == std::string::npos) return m;
  const std::string &xml = plugin.innerxml();
  for (const Entity e : entitiesFromScopedName(Inside(xml, "jointName"), ecm, model))
    if (ecm.Component<components::Joint>(e)) m.joint = m.link = e;
  if (m.joint == kNullEntity) return m;
  if (const auto *child = ecm.Component<components::ChildLinkName>(m.joint))
    if (const Entity link = ecm.EntityByComponents(components::Link(), components::Name(child->Data()), components::ParentEntity(ecm.ParentEntity(m.joint))); link != kNullEntity) m.link = link;
  m.slowdown = NumberIn(xml, "rotorVelocitySlowdownSim", 10), m.constant = NumberIn(xml, "motorConstant", m.constant);
  m.moment = NumberIn(xml, "momentConstant", m.moment), m.fastest = NumberIn(xml, "maxRotVelocity", m.fastest);
  if (const auto *axis = ecm.Component<components::JointAxis>(m.joint)) m.axis = axis->Data().Xyz();
  return m;
}

}  // namespace robosim

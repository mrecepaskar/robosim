// Reads an airframe.hpp out of the element <plugin name="robosim::Aircraft"> of a model; docs/aircraft.md says what it may hold.
#pragma once

#include <sdf/Element.hh>

#include "airframe.hpp"

namespace robosim::flight {

/// How the commands from outside belong to an engine.
struct Order {
  int number = 0;
  double full = 1000, slowdown = 10;
};

inline Airframe ReadAirframe(const sdf::ElementPtr &root, std::vector<Order> *orders = nullptr) {
  Airframe a;
  const auto number = [](const sdf::ElementPtr &e, const char *key, double fallback) { return e->Get<double>(key, fallback).first; };
  for (auto e = root->FindElement("surface"); e; e = e->GetNextElement("surface")) {
    Surface s;
    Profile &p = s.profile;
    s.name = e->Get<std::string>("name", "surface").first;
    s.pose = e->Get<Pose3d>("pose", Pose3d::Zero).first;
    s.span = number(e, "span", s.span);
    s.root = number(e, "chord", s.root), s.tip = number(e, "tip_chord", s.root);
    s.strips = std::clamp(e->Get<int>("strips", 6).first, 1, 64);
    s.main = e->Get<bool>("main", false).first;
    p.ratio = number(e, "aspect_ratio", s.span / ((s.root + s.tip) / 2));
    p.slope = number(e, "slope", p.slope), p.zero_lift = number(e, "zero_lift_angle", p.zero_lift);
    p.highest = number(e, "highest_lift", p.highest), p.lowest = -std::fabs(number(e, "lowest_lift", p.zero_lift == 0 ? p.highest : p.lowest));
    p.stall = number(e, "stall_angle", p.stall), p.low_stall = -std::fabs(number(e, "low_stall_angle", p.zero_lift == 0 ? p.stall : p.low_stall));
    p.again = number(e, "stall_return", p.again);
    p.drag = number(e, "drag", p.drag), p.reynolds = number(e, "reynolds", p.reynolds);
    p.moment = number(e, "moment", p.moment);
    for (auto c = e->FindElement("control"); c; c = c->GetNextElement("control")) {
      Control control;
      control.joint = c->Get<std::string>("joint", "").first;
      control.share = std::clamp(number(c, "chord_share", 0.25), 0.02, 0.98);
      control.from = number(c, "from", 0), control.to = number(c, "to", 1), control.gain = number(c, "gain", 1);
      s.controls.push_back(control);
    }
    a.surfaces.push_back(s);
  }
  for (auto e = root->FindElement("propeller"); e; e = e->GetNextElement("propeller")) {
    Engine g;
    Order order;
    g.joint = e->Get<std::string>("joint", "").first;
    g.pose = e->Get<Pose3d>("pose", Pose3d::Zero).first;
    g.propeller.diameter = number(e, "diameter", g.propeller.diameter), g.propeller.pitch = number(e, "pitch", g.propeller.pitch);
    g.propeller.blades = std::max(e->Get<int>("blades", 2).first, 1), g.propeller.chord = number(e, "chord", 1);
    g.turn = e->Get<std::string>("turning_direction", "cw").first == "ccw" ? -1 : 1;
    order.number = e->Get<int>("motor_number", 0).first;
    order.full = number(e, "max_command", 1000), order.slowdown = std::max(number(e, "visual_slowdown", 10), 1.0);
    g.motor.kv = number(e, "kv", g.motor.kv), g.motor.resistance = number(e, "resistance", g.motor.resistance);
    g.motor.ramp = number(e, "ramp", g.motor.ramp), g.motor.most_current = number(e, "highest_current", g.motor.most_current);
    g.motor.idle_current = number(e, "idle_current", g.motor.idle_current), g.motor.battery = number(e, "battery_voltage", g.motor.battery);
    g.motor.inertia = number(e, "inertia", g.motor.inertia);
    a.engines.push_back(g);
    if (orders) orders->push_back(order);
  }
  for (auto e = root->FindElement("body_station"); e; e = e->GetNextElement("body_station"))
    a.stations.push_back({e->Get<Vector3d>("at", Vector3d::Zero).first, number(e, "side", 0), number(e, "top", 0)});
  a.body_drag = root->Get<Vector3d>("body_drag", Vector3d::Zero).first;
  a.body_centre = root->Get<Vector3d>("body_centre", Vector3d::Zero).first;
  a.body_volume = std::max(root->Get<double>("body_volume", 0).first, 0.0);
  a.strength = std::max(root->Get<double>("wing_strength", 0).first, 0.0);
  a.wing_mass = std::max(root->Get<double>("wing_mass", 0).first, 0.0);
  a.Ready();
  return a;
}

}  // namespace robosim::flight

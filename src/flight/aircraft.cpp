// The flight of an aeroplane as a system for Gazebo models: wings and tails in strips,
// propellers with electric motors, wind and gusts. What the SDF can say is in docs/aircraft.md.
#include <cmath>
#include <map>
#include <mutex>
#include <random>
#include <string>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/param.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/SphericalCoordinates.hh>
#include <gz/sim/components/Wind.hh>
#include <gz/transport/Node.hh>

#include "../air.hpp"
#include "../errors.hpp"
#include "../wind.hpp"
#include "surface.hpp"

namespace robosim {

namespace sim = gz::sim;
using gz::math::Pose3d;
using gz::math::Vector3d;

class Aircraft : public sim::System, public sim::ISystemConfigure, public sim::ISystemPreUpdate {
  struct Control {
    std::string name;
    sim::Entity joint = sim::kNullEntity;
    double share = 0.25, from = 0, to = 1, gain = 1, angle = 0;
  };
  struct Surface {
    std::string name;
    Pose3d pose;  // the middle of the quarter chord line: x forwards, y along the span, z up
    double span = 1, root = 0.2, tip = 0.2;
    int strips = 6;
    bool main = false;
    flight::Section section;
    std::vector<Control> controls;
  };
  struct Engine {
    std::string name;
    sim::Entity joint = sim::kNullEntity;
    Pose3d pose;  // the hub; x is the direction of the thrust
    flight::Propeller propeller;
    flight::Motor motor;
    double usual = 14.8;  // V
    double turn = 1, full = 1000, inertia = 4e-5, slowdown = 10;
    int number = 0;
    flight::PropellerLoad load;
  };

 public:
  void Configure(const sim::Entity &entity, const std::shared_ptr<const sdf::Element> &config, sim::EntityComponentManager &ecm,
                 sim::EventManager &) override {
    model_ = sim::Model(entity);
    name_ = model_.Name(ecm);
    const std::string base = config->Get<std::string>("link_name", "base_link").first;
    link_ = sim::Link(model_.LinkByName(ecm, base));
    if (!link_.Valid(ecm)) {
      gzerr << "robosim::Aircraft: " << name_ << " has no link " << base << "\n";
      return;
    }
    link_.EnableVelocityChecks(ecm, true);
    const auto joint = [&](const std::string &joint_name) {
      const sim::Entity j = model_.JointByName(ecm, joint_name);
      if (j == sim::kNullEntity) gzerr << "robosim::Aircraft: " << name_ << " has no joint " << joint_name << "\n";
      else if (!ecm.Component<sim::components::JointPosition>(j)) ecm.CreateComponent(j, sim::components::JointPosition());
      return j;
    };
    const auto number = [](const sdf::ElementPtr &e, const char *key, double fallback) { return e->Get<double>(key, fallback).first; };
    const auto root = config->Clone();
    for (auto e = root->FindElement("surface"); e; e = e->GetNextElement("surface")) {
      Surface s;
      s.name = e->Get<std::string>("name", "surface").first;
      s.pose = e->Get<Pose3d>("pose", Pose3d::Zero).first;
      s.span = number(e, "span", s.span);
      s.root = number(e, "chord", s.root), s.tip = number(e, "tip_chord", s.root);
      s.strips = std::clamp(e->Get<int>("strips", 6).first, 1, 64);
      s.main = e->Get<bool>("main", false).first;
      s.section.aspect_ratio = number(e, "aspect_ratio", s.span / ((s.root + s.tip) / 2));
      s.section.zero_lift = number(e, "zero_lift_angle", s.section.zero_lift);
      s.section.stall = number(e, "stall_angle", s.section.stall);
      s.section.drag = number(e, "drag", s.section.drag);
      s.section.moment = number(e, "moment", s.section.moment);
      for (auto c = e->FindElement("control"); c; c = c->GetNextElement("control")) {
        Control control;
        control.name = c->Get<std::string>("joint", "").first;
        control.joint = joint(control.name);
        control.share = std::clamp(number(c, "chord_share", 0.25), 0.02, 0.98);
        control.from = number(c, "from", 0), control.to = number(c, "to", 1), control.gain = number(c, "gain", 1);
        s.controls.push_back(control);
      }
      surfaces_.push_back(s);
    }
    for (auto e = root->FindElement("propeller"); e; e = e->GetNextElement("propeller")) {
      Engine g;
      g.name = e->Get<std::string>("joint", "").first;
      if (!g.name.empty()) g.joint = joint(g.name);
      g.pose = e->Get<Pose3d>("pose", Pose3d::Zero).first;
      g.propeller.diameter = number(e, "diameter", g.propeller.diameter), g.propeller.pitch = number(e, "pitch", g.propeller.pitch);
      g.propeller.blades = std::max(e->Get<int>("blades", 2).first, 1), g.propeller.chord = number(e, "chord", 1);
      g.turn = e->Get<std::string>("turning_direction", "cw").first == "ccw" ? -1 : 1;  // seen from behind
      g.number = e->Get<int>("motor_number", 0).first;
      g.full = number(e, "max_command", 1000), g.slowdown = std::max(number(e, "visual_slowdown", 10), 1.0);
      g.motor.kv = number(e, "kv", g.motor.kv), g.motor.resistance = number(e, "resistance", g.motor.resistance);
      g.motor.idle_current = number(e, "idle_current", g.motor.idle_current), g.motor.battery = number(e, "battery_voltage", g.motor.battery);
      g.inertia = g.motor.inertia = number(e, "inertia", g.motor.inertia);
      g.usual = g.motor.battery;
      engines_.push_back(g);
    }
    body_drag_ = config->Get<Vector3d>("body_drag", Vector3d::Zero).first;
    body_centre_ = config->Get<Vector3d>("body_centre", Vector3d::Zero).first;
    body_volume_ = std::max(config->Get<double>("body_volume", 0).first, 0.0);
    turbulence_ = config->Get<double>("turbulence", 0).first;
    random_.seed(config->Get<int>("seed", 1).first);
    node_.Subscribe("/" + name_ + "/command/motor_speed", &Aircraft::OnCommand, this);
    state_ = node_.Advertise<gz::msgs::Param>("/model/" + name_ + "/aircraft");
  }

  void PreUpdate(const sim::UpdateInfo &info, sim::EntityComponentManager &ecm) override {
    if (info.paused || !link_.Valid(ecm)) return;
    const auto pose = link_.WorldPose(ecm);
    const auto velocity = link_.WorldLinearVelocity(ecm), rate = link_.WorldAngularVelocity(ecm);
    if (!pose || !velocity || !rate) return;
    const double dt = std::chrono::duration<double>(info.dt).count();
    const auto &q = pose->Rot();
    const double density = robosim::ClimateOf(ecm).Density(pose->Pos().Z());

    const Vector3d wind = air_.At(ecm, pose->Pos());
    // All of this in the frame of the link: how it moves through the air.
    const Vector3d through = q.RotateVectorReverse(*velocity - wind) - Gust((*velocity - wind).Length(), pose->Pos().Z(), dt);
    const Vector3d turning = q.RotateVectorReverse(*rate);
    // A gust does not reach both wing tips, nor nose and tail, at once.
    const auto differs = [&](const Vector3d &at) { return q.RotateVectorReverse(wind - air_.At(ecm, pose->Pos() + q.RotateVector(at))); };
    Vector3d force, torque;  // about the origin of the link

    double current = 0, thrust = 0;
    const auto *supply = ecm.Component<SupplyComponent>(sim::topLevelModel(model_.Entity(), ecm));
    Drain drain{0, 0};
    for (auto &g : engines_) {
      double command = 0;
      {
        std::lock_guard lock(mutex_);
        if (const auto it = commands_.find(g.number); it != commands_.end()) command = it->second;
      }
      const Vector3d hub = through + turning.Cross(g.pose.Pos()) + differs(g.pose.Pos()), axis = g.pose.Rot().RotateVector(Vector3d::UnitX);
      const double axial = hub.Dot(axis);
      g.load = g.propeller.Load(g.motor.speed, axial, density);
      const MotorState &state = StateOf(ecm, g.joint);
      g.load.thrust *= state.thrust, g.load.torque *= state.thrust;
      if (supply) g.motor.battery = g.usual * supply->Data().push;
      g.motor.Step(command / g.full * state.speed, g.load.torque, dt);
      drain.watts += std::max(g.motor.current, 0.0) * std::clamp(command / g.full, 0.0, 1.0) * g.motor.battery;
      drain.most += g.usual * g.usual / g.motor.resistance / 4;
      // Air from the side pushes on the disk a little, too.
      const Vector3d aside = hub - axis * axial;
      const double swept = flight::kPi * g.propeller.diameter * g.propeller.diameter / 4;
      const Vector3d push = axis * g.load.thrust - aside * (0.04 * density * swept * g.motor.speed * g.propeller.diameter / 2);
      force += push;
      // The motor turns the plane the other way, and the disk is a gyroscope.
      torque += g.pose.Pos().Cross(push) - axis * (g.turn * g.motor.torque) - turning.Cross(axis * (g.turn * g.inertia * g.motor.speed));
      if (g.joint != sim::kNullEntity) SetSpeed(ecm, g.joint, g.turn * g.motor.speed / g.slowdown);
      current += g.motor.current, thrust += g.load.thrust;
    }

    if (supply) {
      if (auto *there = ecm.Component<DrainComponent>(sim::topLevelModel(model_.Entity(), ecm))) there->Data() = drain;
      else ecm.CreateComponent(sim::topLevelModel(model_.Entity(), ecm), DrainComponent(drain));
    }

    double lift = 0, drag = 0, alpha = 0;
    const Vector3d still = through;
    const double speed = still.Length();
    double main_lift = 0, main_area = 0, main_ratio = 6;
    for (const bool main : {true, false}) {
      for (auto &s : surfaces_) {
        if (s.main != main) continue;
        for (auto &c : s.controls)
          if (const auto at = ecm.Component<sim::components::JointPosition>(c.joint); at && !at->Data().empty()) c.angle = at->Data()[0] * c.gain;
        const double width = s.span / s.strips;
        for (int i = 0; i < s.strips; ++i) {
          const double along = (i + 0.5) / s.strips, chord = s.root + (s.tip - s.root) * std::fabs(2 * along - 1);
          const Vector3d at = s.pose.CoordPositionAdd(Vector3d(0, (along - 0.5) * s.span, 0));
          Vector3d air = through + turning.Cross(at) + differs(at);
          for (const auto &g : engines_) {  // in the slipstream of a propeller
            const Vector3d behind = g.pose.Rot().RotateVectorReverse(at - g.pose.Pos());
            const double away = std::hypot(behind.Y(), behind.Z()), radius = g.propeller.diameter * 0.40;
            if (behind.X() < 0 && away < radius + width / 2)
              air += g.pose.Rot().RotateVector(Vector3d(std::clamp((radius + width / 2 - away) / width, 0.0, 1.0) * 1.8 * g.load.induced, 0, 0));
          }
          if (!main && main_area > 0 && std::fabs(s.pose.Rot().RotateVector(Vector3d::UnitZ).Z()) > 0.5 && speed > 1) {
            // The wing leaves its air moving down.
            const double cl = main_lift / (0.5 * density * speed * speed * main_area);
            air.Z() += std::clamp(1.6 * cl / (flight::kPi * main_ratio), -0.3, 0.3) * speed;
          }
          const Vector3d local = s.pose.Rot().RotateVectorReverse(air);
          const double v2 = local.X() * local.X() + local.Z() * local.Z();
          if (v2 < 1e-4) continue;
          const double v = std::sqrt(v2), a = std::atan2(-local.Z(), local.X());
          double deflection = 0, share = 0;
          for (const auto &c : s.controls)
            if (along >= c.from && along <= c.to) deflection = c.angle, share = c.share;
          const auto k = s.section.At(a, deflection, share);
          const double pressure = 0.5 * density * v2 * chord * width;
          const Vector3d up(-local.Z() / v, 0, local.X() / v), back(-local.X() / v, 0, -local.Z() / v);
          const Vector3d f = s.pose.Rot().RotateVector(up * (k.lift * pressure) + back * (k.drag * pressure));
          force += f;
          torque += at.Cross(f) + s.pose.Rot().RotateVector(Vector3d(0, -k.moment * pressure * chord, 0));
          if (main) main_lift += k.lift * pressure, main_area += chord * width, main_ratio = s.section.aspect_ratio, alpha += a * chord * width;
          lift += k.lift * pressure * std::fabs(s.pose.Rot().RotateVector(Vector3d::UnitZ).Z()), drag += k.drag * pressure;
        }
      }
    }
    if (main_area > 0) alpha /= main_area;
    const Vector3d hull = through + turning.Cross(body_centre_);
    const Vector3d resist = -0.5 * density * Vector3d(body_drag_.X() * std::fabs(hull.X()) * hull.X(), body_drag_.Y() * std::fabs(hull.Y()) * hull.Y(),
                                                      body_drag_.Z() * std::fabs(hull.Z()) * hull.Z());
    force += resist, torque += body_centre_.Cross(resist), drag -= resist.X();

    torque += flight::BodyMoment(body_volume_, through, density);

    if (!force.IsFinite() || !torque.IsFinite()) return;
    link_.AddWorldWrench(ecm, q.RotateVector(force), q.RotateVector(torque));

    if (info.simTime >= next_ || info.simTime + std::chrono::seconds(1) < next_) {  // the time may go back
      next_ = info.simTime + std::chrono::milliseconds(100);
      gz::msgs::Param out;
      auto &stamp = *out.mutable_header()->mutable_stamp();
      stamp.set_sec(std::chrono::duration_cast<std::chrono::seconds>(info.simTime).count());
      stamp.set_nsec((info.simTime % std::chrono::seconds(1)).count());
      const auto add = [&](const char *key, double value) {
        auto &any = (*out.mutable_params())[key];
        any.set_type(gz::msgs::Any::DOUBLE), any.set_double_value(value);
      };
      add("airspeed", speed), add("angle_of_attack", alpha), add("side_slip", speed > 1 ? std::asin(std::clamp(-through.Y() / speed, -1.0, 1.0)) : 0);
      add("lift", lift), add("drag", drag), add("thrust", thrust), add("current", current), add("air_density", density);
      add("rpm", engines_.empty() ? 0 : engines_[0].motor.speed * 30 / flight::kPi);
      state_.Publish(out);
    }
  }

 private:
  void OnCommand(const gz::msgs::Actuators &message) {
    std::lock_guard lock(mutex_);
    for (int i = 0; i < message.velocity_size(); ++i) commands_[i] = message.velocity(i);
  }

  static void SetSpeed(sim::EntityComponentManager &ecm, sim::Entity joint, double speed) {
    if (auto command = ecm.Component<sim::components::JointVelocityCmd>(joint)) *command = sim::components::JointVelocityCmd({speed});
    else ecm.CreateComponent(joint, sim::components::JointVelocityCmd({speed}));
  }

  /// Gusts of the Dryden model near the ground (MIL-F-8785C), each axis as a filter of the first order.
  Vector3d Gust(double speed, double height, double dt) {
    if (turbulence_ <= 0) return Vector3d::Zero;
    const double feet = std::clamp(height * 3.281, 10.0, 1000.0), low = std::pow(0.177 + 0.000823 * feet, 0.4);
    const double down = 0.1 * turbulence_, length = feet / 3.281, wide = length / std::pow(low, 3);
    const double sigma[3] = {down / low, down / low, down}, scale[3] = {wide, wide, length};
    std::normal_distribution<double> normal;
    for (int i = 0; i < 3; ++i) {
      const double keep = std::exp(-std::max(speed, 1.0) * dt / scale[i]);
      gust_[i] = keep * gust_[i] + sigma[i] * std::sqrt(1 - keep * keep) * normal(random_);
    }
    return gust_;
  }

  sim::Model model_;
  sim::Link link_;
  std::string name_;
  std::vector<Surface> surfaces_;
  std::vector<Engine> engines_;
  AirAround air_;
  Vector3d body_drag_, body_centre_, gust_;
  double turbulence_ = 0, body_volume_ = 0;
  std::mt19937 random_;
  std::mutex mutex_;
  std::map<int, double> commands_;
  std::chrono::steady_clock::duration next_{0};
  gz::transport::Node node_;
  gz::transport::Node::Publisher state_;
};

}  // namespace robosim

GZ_ADD_PLUGIN(robosim::Aircraft, gz::sim::System, robosim::Aircraft::ISystemConfigure, robosim::Aircraft::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(robosim::Aircraft, "robosim::Aircraft")

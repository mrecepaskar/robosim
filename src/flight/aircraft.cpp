// The flight of an aeroplane as a system for Gazebo models: airframe.hpp has the forces; this brings them
// together with the wind, the battery, the joints and the topics. What the SDF can say is in docs/aircraft.md.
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
#include <gz/sim/components/ChildLinkName.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/JointAxis.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/SphericalCoordinates.hh>
#include <gz/sim/components/Wind.hh>
#include <gz/transport/Node.hh>

#include "../air.hpp"
#include "../errors.hpp"
#include "../wind.hpp"
#include "airframe_sdf.hpp"

namespace robosim {

namespace sim = gz::sim;
using gz::math::Pose3d;
using gz::math::Vector3d;

class Aircraft : public sim::System, public sim::ISystemConfigure, public sim::ISystemPreUpdate {
  struct Joint {
    sim::Entity id = sim::kNullEntity;
    sim::Link flap;  // what it moves
    Vector3d axis;   // in the frame of that link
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
    plane_ = flight::ReadAirframe(config->Clone(), &orders_);
    for (const sim::Entity link : model_.Links(ecm))
      if (const auto inertial = ecm.Component<sim::components::Inertial>(link)) plane_.mass += inertial->Data().MassMatrix().Mass();
    const auto joint = [&](const std::string &joint_name) {
      Joint j;
      j.id = model_.JointByName(ecm, joint_name);
      if (j.id == sim::kNullEntity) gzerr << "robosim::Aircraft: " << name_ << " has no joint " << joint_name << "\n";
      else if (!ecm.Component<sim::components::JointPosition>(j.id)) ecm.CreateComponent(j.id, sim::components::JointPosition());
      // Physics measures it when somebody asks: the IMU feels the propellers by it.
      if (j.id != sim::kNullEntity && !ecm.Component<sim::components::JointVelocity>(j.id)) ecm.CreateComponent(j.id, sim::components::JointVelocity());
      const auto child = ecm.Component<sim::components::ChildLinkName>(j.id);
      const auto axis = ecm.Component<sim::components::JointAxis>(j.id);
      const auto pose = ecm.Component<sim::components::Pose>(j.id);
      if (child && axis) j.flap = sim::Link(model_.LinkByName(ecm, child->Data())), j.axis = (pose ? pose->Data().Rot() : gz::math::Quaterniond::Identity).RotateVector(axis->Data().Xyz());
      return j;
    };
    for (const auto &s : plane_.surfaces)
      for (const auto &c : s.controls)
        if (!joints_.count(c.joint)) joints_[c.joint] = joint(c.joint);
    for (const auto &g : plane_.engines) {
      if (!g.joint.empty() && !joints_.count(g.joint)) joints_[g.joint] = joint(g.joint);
      usual_.push_back(g.motor.battery);
    }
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
    const sim::Entity whole = sim::topLevelModel(model_.Entity(), ecm);

    // All of this in the frame of the link: how it moves through the air.
    const Vector3d wind = air_.At(ecm, pose->Pos());
    flight::Motion air;
    air.density = robosim::ClimateOf(ecm).Density(pose->Pos().Z());
    air.through = q.RotateVectorReverse(*velocity - wind) - Gust((*velocity - wind).Length(), pose->Pos().Z(), dt);
    air.turning = q.RotateVectorReverse(*rate);
    // A gust does not reach both wing tips, nor nose and tail, at once.
    const robosim::WindNow blowing = air_.Now(ecm);
    if (blowing.on) air.differs = [&](const Vector3d &at) { return q.RotateVectorReverse(wind - air_.At(blowing, pose->Pos() + q.RotateVector(at))); };
    air.up = q.RotateVectorReverse(Vector3d::UnitZ);
    if (const auto *below = ecm.Component<GroundBelowComponent>(whole)) air.height = below->Data().height + pose->Pos().Z() - sim::worldPose(whole, ecm).Pos().Z();
    else ecm.CreateComponent(whole, GroundBelowComponent(GroundBelow()));

    for (auto &s : plane_.surfaces)
      for (auto &c : s.controls)
        if (const auto at = ecm.Component<sim::components::JointPosition>(joints_[c.joint].id); at && !at->Data().empty()) c.angle = at->Data()[0];
    const auto *supply = ecm.Component<SupplyComponent>(whole);
    for (size_t i = 0; i < plane_.engines.size(); ++i) {
      auto &g = plane_.engines[i];
      double command = 0;
      {
        std::lock_guard lock(mutex_);
        if (const auto it = commands_.find(orders_[i].number); it != commands_.end()) command = it->second;
      }
      const MotorState &state = StateOf(ecm, joints_[g.joint].id);
      g.throttle = command / orders_[i].full, g.speed_share = state.speed, g.thrust_share = state.thrust;
      if (supply) g.motor.battery = usual_[i] * supply->Data().push;
    }

    const bool whole_before = !plane_.Broken(0) && !plane_.Broken(1);
    const auto out = plane_.Step(air, dt);
    if (!out.force.IsFinite() || !out.torque.IsFinite()) return;
    if (whole_before && (plane_.Broken(0) || plane_.Broken(1)))
      gzerr << "robosim::Aircraft: " << name_ << ": the " << (plane_.Broken(0) ? "left" : "right") << " wing broke at " << air.through.Length() << " m/s: its root was bent harder than wing_strength allows\n";
    link_.AddWorldWrench(ecm, q.RotateVector(out.force), q.RotateVector(out.torque));

    // What the air puts on the flaps, the servos have to hold.
    std::map<std::string, double> hinges;
    for (const auto &s : plane_.surfaces)
      for (const auto &c : s.controls) hinges[c.joint] += c.torque;
    for (const auto &[joint, torque] : hinges) {
      const Joint &j = joints_[joint];
      if (!j.flap.Valid(ecm)) continue;
      if (const auto at = j.flap.WorldPose(ecm)) {
        const Vector3d turn = at->Rot().RotateVector(j.axis) * std::clamp(torque, -5.0, 5.0);
        j.flap.AddWorldWrench(ecm, Vector3d::Zero, turn), link_.AddWorldWrench(ecm, Vector3d::Zero, -turn);
      }
    }

    Drain drain{0, 0};
    for (size_t i = 0; i < plane_.engines.size(); ++i) {
      const auto &g = plane_.engines[i];
      drain.watts += g.motor.current * g.motor.share * g.motor.battery;
      drain.most += usual_[i] * usual_[i] / g.motor.resistance / 4;
      if (const auto id = joints_[g.joint].id; id != sim::kNullEntity) SetSpeed(ecm, id, g.turn * g.motor.speed / orders_[i].slowdown);
    }
    if (supply) {
      if (auto *there = ecm.Component<DrainComponent>(whole)) there->Data() = drain;
      else ecm.CreateComponent(whole, DrainComponent(drain));
    }

    if (info.simTime >= next_ || info.simTime + std::chrono::seconds(1) < next_) {  // the time may go back
      next_ = info.simTime + std::chrono::milliseconds(100);
      gz::msgs::Param message;
      auto &stamp = *message.mutable_header()->mutable_stamp();
      stamp.set_sec(std::chrono::duration_cast<std::chrono::seconds>(info.simTime).count());
      stamp.set_nsec((info.simTime % std::chrono::seconds(1)).count());
      const auto add = [&](const char *key, double value) {
        auto &any = (*message.mutable_params())[key];
        any.set_type(gz::msgs::Any::DOUBLE), any.set_double_value(value);
      };
      const auto &r = plane_.report;
      const double speed = air.through.Length();
      add("airspeed", speed), add("angle_of_attack", r.alpha), add("side_slip", speed > 1 ? std::asin(std::clamp(-air.through.Y() / speed, -1.0, 1.0)) : 0);
      add("lift", r.lift), add("drag", r.drag), add("thrust", r.thrust), add("current", r.current), add("air_density", air.density);
      add("rpm", plane_.engines.empty() ? 0 : plane_.engines[0].motor.speed * 30 / flight::kPi);
      add("stalled", r.stalled), add("load_factor", plane_.mass > 0 ? out.force.Z() / plane_.mass / 9.80665 : 0), add("wing_load", r.bending);
      add("height", std::min(air.height, 200.0));
      state_.Publish(message);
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
  flight::Airframe plane_;
  std::vector<flight::Order> orders_;  // one for each engine
  std::vector<double> usual_;          // the voltages of their batteries
  std::map<std::string, Joint> joints_;
  AirAround air_;
  Vector3d gust_;
  double turbulence_ = 0;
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

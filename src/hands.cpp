#include "hands.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <mutex>
#include <optional>
#include <stdexcept>

#include <gz/msgs/double.pb.h>
#include <gz/msgs/twist.pb.h>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointAxis.hh>
#include <gz/sim/components/JointEffortLimitsCmd.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointPositionLimitsCmd.hh>
#include <gz/sim/components/JointType.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Static.hh>
#include <gz/transport/Node.hh>
#include <gz/transport/TopicUtils.hh>
#include <sdf/JointAxis.hh>
#include <sdf/Model.hh>
#include <sdf/Plugin.hh>

#include "words.hpp"

namespace robosim {

using gz::math::Vector3d;
using gz::sim::Entity;
using gz::sim::EntityComponentManager;
namespace components = gz::sim::components;

namespace {

// Pulls like a spring that stops without swinging, at most as hard as this many times gravity.
constexpr double kStiffness = 6;  // rad/s
constexpr double kStrongest = 4 * 9.8;

struct Drives {
  rs_drive_kind kind = RS_DRIVE_NONE;
  std::string topic;
};

struct OneJoint {
  rs_joint view{};
  Entity top = 0;
  std::string topic;  // of the controller that the model brings for it
  std::optional<double> target;
  double strength = 0;  // of its motor
  bool let_go = false, started = false;
};

std::string Text(const sdf::ElementPtr &e, const char *name) { return e && e->HasElement(name) ? e->Get<std::string>(name) : ""; }

std::string Valid(const std::string &topic) {
  const std::string t = gz::transport::TopicUtils::AsValidTopic(topic);
  return t.empty() || t[0] == '/' ? t : '/' + t;
}

Drives DrivesOf(const sdf::Plugin &plugin, const std::string &model) {
  const std::string &name = plugin.Name();
  const auto is = [&](const char *kind) { return name == std::string("gz::sim::systems::") + kind || name == std::string("ignition::gazebo::systems::") + kind; };
  const sdf::ElementPtr e = plugin.Element();
  const std::string usual = "/model/" + model + "/";
  std::string topic = Text(e, "topic");
  if (is("MulticopterVelocityControl")) {
    const std::string space = Text(e, "robotNamespace"), sub = Text(e, "commandSubTopic");
    return {RS_DRIVE_AIR, Valid(space + "/" + (sub.empty() ? "cmd_vel" : sub))};
  }
  if (is("TrackedVehicle")) {
    const std::string prefix = Text(e, "topic_prefix");
    topic = Text(e, "velocity_topic");
    return {RS_DRIVE_GROUND, Valid(topic.empty() ? (prefix.empty() ? "/model/" + model : prefix) + "/cmd_vel" : topic)};
  }
  if (is("AckermannSteering") && topic.empty() && e && !e->HasElement("use_actuator_msg")) topic = e->HasElement("sub_topic") ? usual + Text(e, "sub_topic") : "";
  if (is("AckermannSteering") && e && e->HasElement("use_actuator_msg") && e->Get<bool>("use_actuator_msg")) return {};
  if (is("DiffDrive") || is("AckermannSteering") || is("MecanumDrive")) return {RS_DRIVE_GROUND, Valid(topic.empty() ? usual + "cmd_vel" : topic)};
  if (is("VelocityControl")) return {RS_DRIVE_AIR, Valid(topic.empty() ? usual + "cmd_vel" : topic)};
  return {};
}

// Where a JointPositionController of the model listens for this joint, or nothing.
std::string ControllerOf(const sdf::Plugin &plugin, const std::string &model, const std::string &joint) {
  if (plugin.Name().find("::JointPositionController") == std::string::npos) return "";
  const sdf::ElementPtr e = plugin.Element();
  bool mine = false;
  if (e && e->HasElement("joint_name"))
    for (auto j = e->GetElement("joint_name"); j; j = j->GetNextElement("joint_name")) mine |= j->Get<std::string>() == joint;
  if (!mine) return "";
  if (const std::string topic = Text(e, "topic"); !topic.empty()) return Valid(topic);
  if (const std::string sub = Text(e, "sub_topic"); !sub.empty()) return Valid("/model/" + model + "/" + sub);
  if (e->HasElement("use_actuator_msg") && e->Get<bool>("use_actuator_msg")) return "";
  const int index = e->HasElement("joint_index") ? e->Get<int>("joint_index") : 0;
  return Valid("/model/" + model + "/joint/" + joint + "/" + std::to_string(index) + "/cmd_pos");
}

}  // namespace

struct Hands::Impl {
  mutable std::mutex mutex;
  std::map<rs_id, OneJoint> joints;
  std::map<rs_id, Drives> drives;  // by top-level model
  rs_id watched = 0;               // the model whose joints are shown
  bool known = false;
  gz::transport::Node node;
  std::map<std::string, gz::transport::Node::Publisher> publishers;

  struct Grip {
    rs_id entity = 0;
    bool fresh = false;  // the point is still in the world frame
    Entity link = 0;
    Vector3d point, target, last;
    double mass = 0;
  };
  std::optional<Grip> grip;

  struct Push {
    std::string model, link;
    Vector3d force, torque, at;
    bool body = false, has_at = false;
    double left = 0;  // seconds; infinite until it is stopped
    std::string wrong;
  };
  std::vector<Push> pushes;

  void PushAll(const gz::sim::UpdateInfo &info, EntityComponentManager &ecm) {
    const double dt = std::chrono::duration<double>(info.dt).count();
    if (pushes.empty() || info.paused || dt <= 0) return;
    for (auto &p : pushes) {
      const Entity model = ecm.EntityByComponents(components::Model(), components::Name(p.model));
      Entity link = 0;
      if (model != gz::sim::kNullEntity)
        ecm.Each<components::Link, components::Name>([&](const Entity &id, const auto *, const auto *name) {
          if (topLevelModel(id, ecm) != model || (!p.link.empty() && name->Data() != p.link)) return true;
          link = id;
          return false;
        });
      const auto *still = link ? ecm.Component<components::Static>(model) : nullptr;
      if (!link || (still && still->Data())) {
        p.left = 0;
        continue;
      }
      const auto pose = worldPose(link, ecm);
      const auto *inertial = ecm.Component<components::Inertial>(link);
      const Vector3d centre = inertial ? inertial->Data().Pose().Pos() : Vector3d::Zero;
      const Vector3d force = p.body ? pose.Rot().RotateVector(p.force) : p.force, torque = p.body ? pose.Rot().RotateVector(p.torque) : p.torque;
      // A wrench of Gazebo works at the origin of the link.
      gz::sim::Link(link).AddWorldWrench(ecm, force, torque + pose.Rot().RotateVector(p.has_at ? p.at : centre).Cross(force));
      p.left -= dt;
    }
    pushes.erase(std::remove_if(pushes.begin(), pushes.end(), [&](const Push &p) { return p.left <= dt / 2; }), pushes.end());
  }

  template <typename M>
  gz::transport::Node::Publisher &To(const std::string &topic) {
    auto &p = publishers[topic];
    if (!p.Valid()) p = node.Advertise<M>(topic);
    if (!p.Valid()) throw std::runtime_error("cannot publish on " + topic);
    return p;
  }

  void Read(const EntityComponentManager &ecm) {
    known = true;
    std::map<rs_id, OneJoint> found;
    std::map<Entity, std::vector<std::pair<std::string, const sdf::Model *>>> models;  // by top-level model
    drives.clear();
    ecm.Each<components::Model, components::ModelSdf, components::Name>([&](const Entity &id, const auto *, const auto *sdf, const auto *name) {
      const Entity top = topLevelModel(id, ecm);
      models[top].emplace_back(name->Data(), &sdf->Data());
      for (const auto &plugin : sdf->Data().Plugins())
        if (const Drives d = DrivesOf(plugin, name->Data()); d.kind != RS_DRIVE_NONE && !d.topic.empty()) drives[top] = d;
      return true;
    });
    ecm.Each<components::Joint, components::Name, components::ParentEntity, components::JointType, components::JointAxis>(
        [&](const Entity &id, const auto *, const auto *name, const auto *, const auto *type, const auto *axis) {
          if (type->Data() != sdf::JointType::REVOLUTE && type->Data() != sdf::JointType::CONTINUOUS && type->Data() != sdf::JointType::PRISMATIC) return true;
          const Entity top = topLevelModel(id, ecm);
          if (const auto *still = ecm.Component<components::Static>(top); still && still->Data()) return true;
          OneJoint j;
          if (const auto old = joints.find(id); old != joints.end()) j = old->second;
          j.top = top;
          j.view.id = id, j.view.model = top;
          std::snprintf(j.view.name, sizeof j.view.name, "%s", name->Data().c_str());
          j.view.slides = type->Data() == sdf::JointType::PRISMATIC;
          j.view.lower = axis->Data().Lower(), j.view.upper = axis->Data().Upper();
          j.view.endless = type->Data() == sdf::JointType::CONTINUOUS || !(j.view.upper - j.view.lower < 1e6);
          j.strength = axis->Data().Effort();
          bool taken = false;
          for (const auto &[model, sdf] : models[top])
            for (const auto &plugin : sdf->Plugins()) {
              if (const std::string topic = ControllerOf(plugin, model, name->Data()); !topic.empty()) j.topic = topic;
              // The wheels and rotors of its own systems are not for hands.
              if (plugin.Element() && plugin.Element()->ToString("").find(">" + name->Data() + "<") != std::string::npos) taken = true;
            }
          if (j.view.endless && taken) return true;
          if (j.view.lower == j.view.upper) return true;
          found[id] = j;
          return true;
        });
    joints = std::move(found);
    if (grip && grip->link && !ecm.HasEntity(grip->link)) grip.reset();
  }

  void PullOnce(const gz::sim::UpdateInfo &info, EntityComponentManager &ecm) {
    if (!grip) return;
    Grip &g = *grip;
    if (g.fresh) {
      Entity link = g.entity;
      while (link && link != gz::sim::kNullEntity && !ecm.Component<components::Link>(link)) {
        const auto *up = ecm.Component<components::ParentEntity>(link);
        link = up ? up->Data() : 0;
      }
      const Entity top = link ? topLevelModel(link, ecm) : 0;
      const auto *still = top ? ecm.Component<components::Static>(top) : nullptr;
      if (!link || (still && still->Data())) return grip.reset();
      g.link = link, g.fresh = false, g.last = g.point;
      g.point = worldPose(link, ecm).Inverse().CoordPositionAdd(g.point);
      ecm.Each<components::Link, components::Inertial>([&](const Entity &id, const auto *, const auto *inertial) {
        if (topLevelModel(id, ecm) == top) g.mass += inertial->Data().MassMatrix().Mass();
        return true;
      });
    }
    if (!ecm.HasEntity(g.link)) return grip.reset();
    const double dt = std::chrono::duration<double>(info.dt).count();
    if (info.paused || dt <= 0) return;
    const auto pose = worldPose(g.link, ecm);
    const Vector3d at = pose.CoordPositionAdd(g.point), speed = (at - g.last) / dt;
    g.last = at;
    Vector3d push = (g.target - at) * kStiffness * kStiffness - speed * 2 * kStiffness;
    if (push.Length() > kStrongest) push = push.Normalized() * kStrongest;
    // Gazebo wants the place from the centre of mass on, in the frame of the link.
    const auto *inertial = ecm.Component<components::Inertial>(g.link);
    gz::sim::Link(g.link).AddWorldForce(ecm, push * g.mass, g.point - (inertial ? inertial->Data().Pose().Pos() : Vector3d::Zero));
  }
};

Hands::Hands() : impl_(std::make_unique<Impl>()) {}
Hands::~Hands() = default;

void Hands::PreUpdate(const gz::sim::UpdateInfo &info, EntityComponentManager &ecm) {
  std::lock_guard lock(impl_->mutex);
  for (auto &[id, j] : impl_->joints) {
    if (j.top == impl_->watched && !ecm.Component<components::JointPosition>(id)) ecm.CreateComponent(id, components::JointPosition());
    if (j.let_go) {
      // A velocity that is left behind would hold the joint like a brake; a force of nothing frees it.
      ecm.RemoveComponent<components::JointVelocityCmd>(id);
      ecm.SetComponentData<components::JointForceCmd>(id, {0.0});
      if (!j.view.endless) ecm.SetComponentData<components::JointPositionLimitsCmd>(id, {{j.view.lower, j.view.upper}});
      j.let_go = j.started = false;
    }
    if (!j.target || !j.topic.empty()) continue;
    double speed = *j.target;
    if (!j.view.endless) {
      const auto *at = ecm.Component<components::JointPosition>(id);
      if (!at || at->Data().empty()) continue;
      // Half of the way in a tenth of a second, but no faster than people are used to from machines.
      const double most = j.view.slides ? 0.5 : 1.5;
      speed = std::clamp((*j.target - at->Data()[0]) * 7, -most, most);
    }
    if (!j.started) {
      // Without a limit the engine moves joints through their ends.
      const double most = std::isfinite(j.strength) && j.strength > 0 ? std::min(j.strength, 1e6) : 1e6;
      ecm.SetComponentData<components::JointEffortLimitsCmd>(id, {{-most, most}});
      // At its end the engine lets no motor move a joint. The target stays inside of the ends anyway.
      if (!j.view.endless) ecm.SetComponentData<components::JointPositionLimitsCmd>(id, {{j.view.lower - 0.1, j.view.upper + 0.1}});
      j.started = true;
    }
    ecm.SetComponentData<components::JointVelocityCmd>(id, {speed});
  }
  impl_->PullOnce(info, ecm);
  impl_->PushAll(info, ecm);
}

void Hands::PostUpdate(const gz::sim::UpdateInfo &, const EntityComponentManager &ecm) {
  std::lock_guard lock(impl_->mutex);
  if (!impl_->known || ecm.HasNewEntities() || ecm.HasEntitiesMarkedForRemoval()) impl_->Read(ecm);
  if (!impl_->watched) return;
  for (auto &[id, j] : impl_->joints)
    if (const auto *at = j.top == impl_->watched ? ecm.Component<components::JointPosition>(id) : nullptr; at && !at->Data().empty()) j.view.position = at->Data()[0];
}

void Hands::Forget() {
  std::lock_guard lock(impl_->mutex);
  impl_->joints.clear(), impl_->grip.reset(), impl_->pushes.clear(), impl_->known = false;
}

std::vector<rs_joint> Hands::Joints(rs_id model) {
  std::lock_guard lock(impl_->mutex);
  impl_->watched = model;
  std::vector<rs_joint> out;
  for (const auto &[id, j] : impl_->joints) {
    if (j.top != model) continue;
    if (!j.topic.empty()) impl_->To<gz::msgs::Double>(j.topic);  // who listens finds it before the first message
    out.push_back(j.view);
    out.back().held = j.target.has_value();
    out.back().target = j.target.value_or(0);
  }
  return out;
}

void Hands::MoveJoint(rs_id joint, rs_joint_move how, double value) {
  std::lock_guard lock(impl_->mutex);
  const auto at = impl_->joints.find(joint);
  if (at == impl_->joints.end()) throw std::runtime_error("there is no such joint");
  OneJoint &j = at->second;
  impl_->watched = j.top;  // its position is needed
  if (how == RS_JOINT_FREE) {
    j.let_go = j.target && j.topic.empty();
    j.target.reset();
    return;
  }
  if (!std::isfinite(value)) throw std::runtime_error("not a number");
  j.target = j.view.endless ? value : std::clamp(value, j.view.lower, j.view.upper);
  j.let_go = false;
  if (j.topic.empty()) return;
  gz::msgs::Double m;
  m.set_data(*j.target);
  impl_->To<gz::msgs::Double>(j.topic).Publish(m);
}

rs_drive_kind Hands::DriveKind(rs_id model) const {
  std::lock_guard lock(impl_->mutex);
  const auto at = impl_->drives.find(model);
  if (at == impl_->drives.end()) return RS_DRIVE_NONE;
  impl_->To<gz::msgs::Twist>(at->second.topic);
  return at->second.kind;
}

void Hands::Drive(rs_id model, const double linear[3], const double angular[3]) {
  std::lock_guard lock(impl_->mutex);
  const auto at = impl_->drives.find(model);
  if (at == impl_->drives.end()) throw std::runtime_error("the model has no system that listens to a velocity");
  gz::msgs::Twist m;
  m.mutable_linear()->set_x(linear[0]), m.mutable_linear()->set_y(linear[1]), m.mutable_linear()->set_z(linear[2]);
  m.mutable_angular()->set_x(angular[0]), m.mutable_angular()->set_y(angular[1]), m.mutable_angular()->set_z(angular[2]);
  impl_->To<gz::msgs::Twist>(at->second.topic).Publish(m);
}

void Hands::Pull(rs_id entity, const double point[3], const double target[3]) {
  std::lock_guard lock(impl_->mutex);
  if (!impl_->grip || impl_->grip->entity != entity) {
    impl_->grip.emplace();
    impl_->grip->entity = entity, impl_->grip->fresh = true;
    impl_->grip->point = {point[0], point[1], point[2]};
  }
  impl_->grip->target = {target[0], target[1], target[2]};
}

void Hands::LetGo() {
  std::lock_guard lock(impl_->mutex);
  impl_->grip.reset();
}

std::string Hands::Push(const std::string &said) {
  Impl::Push p;
  p.left = 0.1;
  bool stop = false;
  const auto three = [](const Word &w) {
    std::string text = w.text;
    std::replace(text.begin(), text.end(), ',', ' ');
    std::istringstream in(text);
    Vector3d v;
    std::string more;
    if (!(in >> v.X() >> v.Y() >> v.Z()) || in >> more || !v.IsFinite()) throw std::runtime_error(w.key + " is three numbers, such as 0,0,10");
    return v;
  };
  for (const Word &w : Words(said)) {
    if (w.key == "model") p.model = w.text;
    else if (w.key == "link") p.link = w.text;
    else if (w.key == "force") p.force = three(w);
    else if (w.key == "torque") p.torque = three(w);
    else if (w.key == "at") p.at = three(w), p.has_at = true;
    else if (w.key == "body") p.body = w.Yes();
    else if (w.key == "seconds") p.left = w.Number(0, 1e6), p.left = p.left > 0 ? p.left : INFINITY;
    else if (w.key == "stop") stop = w.Yes();
    else throw std::runtime_error("push takes model, link, force, torque, at, body, seconds and stop, not " + w.key);
  }
  std::lock_guard lock(impl_->mutex);
  auto &all = impl_->pushes;
  if (stop) all.erase(std::remove_if(all.begin(), all.end(), [&](const auto &o) { return p.model.empty() || o.model == p.model; }), all.end());
  else if (p.force != Vector3d::Zero || p.torque != Vector3d::Zero) {
    if (p.model.empty()) throw std::runtime_error("push: say which, with model=NAME");
    all.push_back(p);
  }
  std::ostringstream out;
  out << "pushes=" << all.size();
  for (const auto &o : all) out << " push=\"" << o.model << ' ' << o.force << "  " << o.torque << ' ' << (std::isfinite(o.left) ? o.left : 0) << '"';
  return out.str();
}

}  // namespace robosim

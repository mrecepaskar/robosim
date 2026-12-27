// What a person does to a running world by hand: drive a robot, move its joints, pull at things.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Types.hh>

#include "robosim/core.h"

namespace robosim {

class Hands {
 public:
  Hands();
  ~Hands();

  // On the physics thread, around every step.
  void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm);
  void PostUpdate(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm);
  void Forget();  // the world went back to its start

  // From any thread. They throw std::runtime_error with a message meant for the user.
  std::vector<rs_joint> Joints(rs_id model);  // their positions follow from the next step on
  void MoveJoint(rs_id joint, rs_joint_move how, double value);
  rs_drive_kind DriveKind(rs_id model) const;
  void Drive(rs_id model, const double linear[3], const double angular[3]);
  void Pull(rs_id entity, const double point[3], const double target[3]);
  void LetGo();
  // "model=crate force=0,0,50 torque=0,0,0 seconds=0.5 link=NAME at=x,y,z body=yes": a push, world frame unless body=yes, at the
  // centre of mass unless `at` says otherwise (frame of the link). seconds=0 lasts until "model=crate stop". Answers what pushes now.
  std::string Push(const std::string &words);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace robosim

// People and animals of a world: SDF's <actor>, a skin that moves with a skeleton along a path.
// Their motion is cut into frames, 30 a second; each is a mesh of its own, which the picture and
// the rays use like any other mesh. Actors with the same skin and animations share them.
#pragma once

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <gz/common/Animation.hh>
#include <gz/math/Pose3.hh>
#include <sdf/Actor.hh>

#include "robosim/core.h"

namespace robosim {

struct Look;

class ActorMotion {
 public:
  // `find` turns the file names of the description into paths.
  ActorMotion(const sdf::Actor &actor, const std::function<std::string(const std::string &, const std::string &)> &find);
  struct State {
    gz::math::Pose3d pose;  // on its path, relative to the place of the actor
    uint32_t frame = 0;
  };
  State At(double seconds) const;
  // For systems that play the animations themselves.
  std::optional<uint32_t> FrameOf(const std::string &animation, double seconds) const;
  // The mesh name for rs_visual, empty for an actor without a skin.
  std::string Mesh() const;
  uint32_t Frames() const;
  double Scale() const { return scale_; }

 private:
  std::shared_ptr<const Look> look_;
  std::vector<gz::common::TrajectoryInfo> paths_;
  double start_ = 0, length_ = 0, scale_ = 1;
  bool loop_ = true, follows_ = false;
};

// The mesh "actor:LOOK:FRAME" of the names above; nothing for other names.
struct ActorPart {
  std::vector<float> positions, normals;
};
struct ActorMesh {
  std::string file;               // of the skin, which has all the rest
  std::vector<ActorPart> parts;   // one per submesh of the file, in its order
};
std::optional<ActorMesh> ReadActorMesh(const std::string &name);

}  // namespace robosim

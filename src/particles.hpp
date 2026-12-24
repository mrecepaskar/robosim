// Smoke, dust and fog from the <particle_emitter> of a world. A particle flies straight on and
// grows evenly, so only its birth is stored and its state is known for any time.
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/msgs/particle_emitter.pb.h>

#include "rays.hpp"
#include "robosim/core.h"

namespace robosim {

struct ParticleSet {
  rs_particle_set view{};  // the first member, so the public pointer is also the owner's
  std::vector<rs_emitter> emitters;
  std::vector<std::vector<rs_particle>> particles;
};

// What rays meet on their way through smoke.
class Smoke {
 public:
  explicit Smoke(const ParticleSet &set);
  bool Empty() const { return puffs_.empty(); }
  // Where the smoke sends a ray back that would otherwise go on for `range`, or `range`. As in
  // Gazebo, at most the scatter ratio of the rays comes back. `chance` picks which.
  double Cast(const Vec3 &origin, const Vec3 &dir, double near, double range, uint64_t chance) const;

 private:
  struct Puff {
    Vec3 center;
    double radius, density, ratio;
  };
  std::vector<Puff> puffs_;
  Bvh bvh_;
};

class Emitter {
 public:
  Emitter(rs_id id, const gz::msgs::ParticleEmitter &settings, uint64_t seed);
  ~Emitter();
  // What a program sent; fields that are not set stay as they are.
  void Change(const gz::msgs::ParticleEmitter &settings);
  // `parent` is where its link is now. Call it once for every step.
  void Step(double from, double to, const gz::math::Pose3d &parent);
  void Clear();
  void Read(double seconds, ParticleSet &out) const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace robosim

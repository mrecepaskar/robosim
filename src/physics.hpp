// The physics engines a world can run on, by the names of `robosim --physics`.
#pragma once

#include <cstdlib>
#include <stdexcept>
#include <string>

namespace robosim {

struct PhysicsEngine {
  const char *name, *library;
};
// The first one is what runs when nothing is said. TPE is left out: in it nothing falls.
inline constexpr PhysicsEngine kPhysicsEngines[] = {{"dart", "gz-physics-dartsim-plugin"},
                                                    {"bullet", "gz-physics-bullet-plugin"},
                                                    {"bullet-featherstone", "gz-physics-bullet-featherstone-plugin"},
                                                    {"mujoco", "gz-physics-mujoco-plugin"}, {"jolt", "gz-physics-jolt-plugin"}};

// ROBOSIM_PHYSICS, as the library Gazebo loads for it; "" leaves it to the world file.
inline std::string AskedPhysicsLibrary() {
  const char *asked = std::getenv("ROBOSIM_PHYSICS");
  if (!asked || !*asked) return "";
  std::string known;
  for (const auto &engine : kPhysicsEngines) {
    if (std::string(asked) == engine.name) return engine.library;
    known += std::string(known.empty() ? "" : ", ") + engine.name;
  }
  throw std::runtime_error(std::string("no physics engine called ") + asked + "; there are " + known);
}

}  // namespace robosim

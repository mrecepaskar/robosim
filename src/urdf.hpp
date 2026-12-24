// Robots written in URDF, as ROS has them. libsdformat reads the format itself; this brings them
// into the state that it needs.
#pragma once

#include <string>

namespace robosim {

// Whether a file name is that of a robot: .urdf, or .xacro, which makes one.
bool IsRobotFile(const std::string &path);
// The text of a robot, ready for libsdformat. A .xacro file goes through the program xacro of
// ROS 2. Throws std::runtime_error.
std::string ReadRobot(const std::string &path, std::string *note = nullptr);
// The same for a text that is no URDF: it stays as it is. `folder` is where it came from, or empty.
// Finds the meshes of package:// and relative names, and gives links without a mass a tiny one:
// libsdformat leaves such links out, with all that hangs on them.
// What could not be found is told in `note`.
std::string PrepareRobot(const std::string &text, const std::string &folder, std::string *note = nullptr);

}  // namespace robosim

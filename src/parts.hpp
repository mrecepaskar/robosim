// A model taken apart: its links, shapes, joints, sensors, lights and plugins as a tree, all that can be set in one of
// them, and parts that are added and taken away.
#pragma once

#include <string>
#include <vector>

#include "robosim/core.h"

namespace robosim {

// All throw std::runtime_error with a message meant for the user.
std::vector<rs_part> Parts(const std::string &sdf);
std::vector<rs_setting> PartSettings(const std::string &sdf, const std::string &path);
std::string PartText(const std::string &sdf, const std::string &path);
std::string AddPart(const std::string &sdf, const std::string &path, const std::string &part);
std::string RemovePart(const std::string &sdf, const std::string &path);

}  // namespace robosim

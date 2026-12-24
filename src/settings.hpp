// The numbers and words in the text of a model that make up how it behaves: masses, friction,
// joints, sensors and plugins.
#pragma once

#include <string>
#include <vector>

#include "robosim/core.h"

namespace robosim {

// Both throw std::runtime_error with a message meant for the user.
std::vector<rs_setting> Settings(const std::string &sdf);
std::string SetSetting(const std::string &sdf, const std::string &path, const std::string &value);

}  // namespace robosim

#pragma once
#include <string>
#include <vector>

#include "link.hpp"

namespace radio {
std::vector<Profile> profiles();
Profile find_profile(const std::string& name);  // throws std::invalid_argument
}  // namespace radio

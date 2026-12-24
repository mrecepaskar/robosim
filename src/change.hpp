// Changes to the text of a model: its size, colours and lights.
#pragma once

#include <string>

#include "robosim/core.h"

namespace robosim {

// Throws std::runtime_error when the text is not a model or the change makes no sense for it.
std::string ChangeSdf(const std::string &sdf, const rs_change &change);

}  // namespace robosim

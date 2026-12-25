// The plan of a world for robots that drive: the map that a perfect run of SLAM would give, as the map server of ROS 2 reads it.
#pragma once

#include <string>

#include "backend.hpp"

namespace robosim {

/// "to=FILE.yaml resolution=0.05 size=60x40 centre=0,0 low=0.1 high=0.6 from=0,0 all=no". Writes FILE.yaml and FILE.pgm; answers what it did.
std::string WriteMap(const Snapshot &now, const std::string &words);

}  // namespace robosim

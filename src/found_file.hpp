#pragma once

#include <filesystem>
#include <string>

#include <gz/common/Filesystem.hh>
#include <gz/common/Util.hh>

namespace robosim {

// As gz::common::findFile. A recording holds the paths of the computer that made it: when nothing lies there,
// the same file of the same model is taken from where the models are here. Empty when there is none.
inline std::string FoundFile(const std::string &path) {
  std::error_code none;
  if (path.empty() || path[0] != '/' || std::filesystem::exists(path, none)) return gz::common::findFile(path);
  // /home/ada/robosim/assets/models/car/meshes/car.glb: car.glb is no model, meshes neither, car is.
  for (size_t cut = path.rfind('/'); cut && cut != std::string::npos; cut = path.rfind('/', cut - 1)) {
    if (path.find('/', cut + 1) == std::string::npos) continue;  // the file itself
    const std::string here = gz::common::findFile("model://" + path.substr(cut + 1), false);
    if (!here.empty() && std::filesystem::exists(here, none)) return here;
  }
  return "";
}

}  // namespace robosim

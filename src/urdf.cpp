#include "urdf.hpp"

#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <tinyxml2.h>
#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#include <stdexcept>
#include <vector>

extern char **environ;

namespace robosim {

namespace fs = std::filesystem;

namespace {

bool EndsWith(const std::string &s, const char *end) {
  const size_t n = std::strlen(end);
  return s.size() >= n && s.compare(s.size() - n, n, end) == 0;
}

std::string RunXacro(const std::string &path) {
  int out[2];
  if (pipe2(out, O_CLOEXEC) != 0) throw std::runtime_error("no pipe for xacro");
  posix_spawn_file_actions_t files;
  posix_spawn_file_actions_init(&files);
  posix_spawn_file_actions_adddup2(&files, out[1], STDOUT_FILENO);
  // The Python of our package is not the one of xacro.
  std::vector<char *> env;
  for (char **e = environ; *e; ++e)
    if (std::strncmp(*e, "PYTHONHOME=", 11) != 0) env.push_back(*e);
  env.push_back(nullptr);
  std::string program = "xacro", file = path;
  char *args[] = {program.data(), file.data(), nullptr};
  pid_t pid = 0;
  const int failed = posix_spawnp(&pid, "xacro", &files, nullptr, args, env.data());
  posix_spawn_file_actions_destroy(&files);
  close(out[1]);
  std::string text;
  if (!failed) {
    char buffer[65536];
    for (ssize_t n; (n = read(out[0], buffer, sizeof buffer)) > 0;) text.append(buffer, static_cast<size_t>(n));
  }
  close(out[0]);
  if (failed) throw std::runtime_error("a .xacro file needs the program xacro: start robosim in a terminal where ROS 2 is set up");
  int status = 0;
  waitpid(pid, &status, 0);
  if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) throw std::runtime_error("xacro failed for " + path + ", its reason is in the terminal");
  return text;
}

// The folder of a ROS package: around the file, then where ROS and Gazebo look.
fs::path FindPackage(const std::string &name, const fs::path &folder) {
  std::error_code none;
  for (fs::path up = folder; !up.empty(); up = up.parent_path()) {
    if (up.filename() == name) return up;
    if (fs::is_directory(up / name, none) && fs::exists(up / name / "package.xml", none)) return up / name;
    if (up == up.parent_path()) break;
  }
  const auto search = [&](const char *variable, const char *below) -> fs::path {
    std::stringstream all(std::getenv(variable) ? std::getenv(variable) : "");
    for (std::string one; std::getline(all, one, ':');)
      if (!one.empty() && fs::is_directory(fs::path(one) / below / name, none)) return fs::path(one) / below / name;
    return {};
  };
  for (const auto &[variable, below] : {std::pair{"AMENT_PREFIX_PATH", "share"}, {"ROS_PACKAGE_PATH", ""}, {"GZ_SIM_RESOURCE_PATH", ""}})
    if (const fs::path found = search(variable, below); !found.empty()) return found;
  return {};
}

std::string FindMesh(const std::string &name, const fs::path &folder) {
  const std::string package = "package://";
  if (name.compare(0, package.size(), package) == 0) {
    std::string rest = name.substr(package.size());
    rest.erase(0, rest.find_first_not_of('/'));
    const size_t slash = rest.find('/');
    if (slash == std::string::npos) return name;
    const fs::path found = FindPackage(rest.substr(0, slash), folder);
    return found.empty() ? name : (found / rest.substr(slash + 1)).string();
  }
  if (name.find("://") != std::string::npos || name.empty() || name[0] == '/' || folder.empty()) return name;
  return (folder / name).lexically_normal().string();
}

}  // namespace

bool IsRobotFile(const std::string &path) { return EndsWith(path, ".urdf") || EndsWith(path, ".xacro"); }

std::string ReadRobot(const std::string &path, std::string *note) {
  std::error_code none;
  const fs::path file = fs::absolute(path, none);
  if (!fs::is_regular_file(file, none)) throw std::runtime_error("there is no file " + path);
  std::string text;
  if (EndsWith(path, ".xacro")) {
    text = RunXacro(file.string());
  } else {
    std::stringstream all;
    all << std::ifstream(file).rdbuf();
    text = all.str();
  }
  return PrepareRobot(text, file.parent_path().string(), note);
}

std::string PrepareRobot(const std::string &text, const std::string &folder, std::string *note) {
  if (text.find("<robot") == std::string::npos) return text;
  tinyxml2::XMLDocument doc;
  if (doc.Parse(text.c_str(), text.size()) != tinyxml2::XML_SUCCESS) throw std::runtime_error(std::string("not a valid URDF: ") + doc.ErrorStr());
  auto *robot = doc.RootElement();
  if (!robot || std::strcmp(robot->Name(), "robot") != 0) return text;

  std::set<std::string> parents;
  for (auto *j = robot->FirstChildElement("joint"); j; j = j->NextSiblingElement("joint"))
    if (const auto *p = j->FirstChildElement("parent"); p && p->Attribute("link")) parents.insert(p->Attribute("link"));
  std::string light;
  std::set<std::string> lost;
  for (auto *link = robot->FirstChildElement("link"); link; link = link->NextSiblingElement("link")) {
    const std::string name = link->Attribute("name") ? link->Attribute("name") : "";
    const bool shaped = link->FirstChildElement("visual") || link->FirstChildElement("collision");
    for (const char *kind : {"visual", "collision"})
      for (tinyxml2::XMLElement *part = link->FirstChildElement(kind), *next; part; part = next) {
        next = part->NextSiblingElement(kind);
        auto *geometry = part->FirstChildElement("geometry");
        auto *mesh = geometry ? geometry->FirstChildElement("mesh") : nullptr;
        if (!mesh || !mesh->Attribute("filename")) continue;
        const std::string found = FindMesh(mesh->Attribute("filename"), folder);
        mesh->SetAttribute("filename", found.c_str());
        std::error_code none;
        const bool package = found.compare(0, 10, "package://") == 0;
        if (!package && (found[0] != '/' || fs::exists(found, none))) continue;
        // Without it: a saved world that names a missing file would not open again.
        lost.insert(package ? "the package " + found.substr(10, found.find('/', 10) - 10) : found);
        link->DeleteChild(part);
      }
    if (link->FirstChildElement("inertial") || name == "world") continue;
    if (!shaped && !parents.count(name)) continue;  // a mere frame
    auto *inertial = link->InsertNewChildElement("inertial");
    inertial->InsertNewChildElement("mass")->SetAttribute("value", 0.01);
    auto *inertia = inertial->InsertNewChildElement("inertia");
    for (const char *axis : {"ixx", "iyy", "izz"}) inertia->SetAttribute(axis, 1e-5);
    for (const char *axis : {"ixy", "ixz", "iyz"}) inertia->SetAttribute(axis, 0);
    light += " " + name;
  }
  if (!light.empty()) std::fprintf(stderr, "[robosim] links without a mass were given 10 g:%s\n", light.c_str());
  if (!lost.empty() && note) {
    *note = "Some of its shapes are missing. Not found: ";
    for (const auto &one : lost) *note += (one == *lost.begin() ? "" : ", ") + one;
    *note += ". Start robosim where the ROS workspace is set up, or add the folder above it to GZ_SIM_RESOURCE_PATH";
  }
  tinyxml2::XMLPrinter out;
  doc.Print(&out);
  return out.CStr();
}

}  // namespace robosim

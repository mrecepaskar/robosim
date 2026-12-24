// The settings of a model: found, changed, and at work in the model that is made of the text.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "robosim/core.h"

static char err[512];
#define CHECK(ok) \
  do { if (!(ok)) { std::fprintf(stderr, "FAIL line %d: %s (%s)\n", __LINE__, #ok, err); std::exit(1); } } while (0)

static std::vector<rs_setting> All(const std::string &sdf) {
  std::vector<rs_setting> all(rs_settings(sdf.c_str(), nullptr, 0, err, sizeof err));
  rs_settings(sdf.c_str(), all.data(), all.size(), err, sizeof err);
  return all;
}
static rs_setting Find(const std::string &sdf, const char *group, const char *name) {
  for (const auto &s : All(sdf)) if (!std::strcmp(s.group, group) && !std::strcmp(s.name, name)) return s;
  for (const auto &s : All(sdf)) std::fprintf(stderr, "%s | %s | %s\n", s.group, s.name, s.value);
  std::fprintf(stderr, "no %s, %s\n", group, name);
  CHECK(false);
  return {};
}
static std::string With(const std::string &sdf, const char *group, const char *name, const char *value) {
  std::string out(rs_set_setting(sdf.c_str(), Find(sdf, group, name).path, value, nullptr, 0, err, sizeof err) + 1, 0);
  if (out.size() == 1) return "";
  rs_set_setting(sdf.c_str(), Find(sdf, group, name).path, value, out.data(), out.size(), err, sizeof err);
  out.pop_back();
  return out;
}
static double Number(const std::string &sdf, const char *group, const char *name) { return std::atof(Find(sdf, group, name).value); }

int main(int argc, char **argv) {
  CHECK(argc == 3);
  const rs_config c{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  rs_world *w = rs_open(&c, err, sizeof err);
  CHECK(w);
  rs_step(w, 1);
  std::vector<rs_entity> all(rs_entities(w, nullptr, 0));
  rs_entities(w, all.data(), all.size());
  rs_id arm = 0;
  for (const auto &e : all) if (!e.parent && !std::strcmp(e.name, "arm")) arm = e.id;
  std::string text(rs_model_sdf(w, arm, nullptr, 0, err, sizeof err) + 1, 0);
  rs_model_sdf(w, arm, text.data(), text.size(), err, sizeof err);
  text.pop_back();

  std::printf("%zu settings\n", All(text).size());
  CHECK(Number(text, "link upper", "mass") == 1.2 && *Find(text, "link upper", "mass").about);
  CHECK(Number(text, "joint shoulder", "axis.dynamics.damping") == 0.02);
  CHECK(Number(text, "sensor upper::imu", "update_rate") == 100);
  CHECK(!std::strcmp(Find(text, "plugin JointStatePublisher", "topic").value, "arm/joints"));

  // The inertia goes along with the mass.
  std::string now = With(text, "link upper", "mass", "2.4");
  CHECK(!now.empty() && Number(now, "link upper", "mass") == 2.4 && std::fabs(Number(now, "link upper", "inertia.iyy") - 0.0325) < 1e-9);
  CHECK(Number(now, "link post", "mass") == 5 && All(now).size() == All(text).size());
  now = With(now, "sensor upper::imu", "update_rate", "50");
  now = With(now, "plugin JointStatePublisher", "topic", "arm/other");
  CHECK(!now.empty() && Number(now, "sensor upper::imu", "update_rate") == 50);

  // What does not fit is refused.
  CHECK(With(text, "link upper", "mass", "heavy").empty() && std::strstr(err, "heavy"));
  CHECK(With(text, "link upper", "mass", "-1").empty());
  CHECK(!rs_set_setting(text.c_str(), "99/1", "1", nullptr, 0, err, sizeof err));
  CHECK(!rs_settings("<sdf version='1.9'/>", nullptr, 0, err, sizeof err));

  // At work: the new arm is heavier and tells its joints on the other topic.
  const rs_pose there{{0, -2, 0}, {1, 0, 0, 0}};
  const rs_id other = rs_spawn(w, now.c_str(), "other", &there, err, sizeof err);
  CHECK(other);
  rs_step(w, 1);
  rs_frames(w, other, nullptr, 0);
  rs_step(w, 1);
  std::vector<rs_frame> frames(rs_frames(w, other, nullptr, 0));
  rs_frames(w, other, frames.data(), frames.size());
  double mass = 0;
  for (const auto &f : frames) if (f.kind == RS_FRAME_MASS && !std::strcmp(f.name, "upper")) mass = f.mass;
  CHECK(mass == 2.4);
  std::vector<rs_topic> topics(rs_topics(w, nullptr, 0) + 8);
  topics.resize(std::min(topics.size(), rs_topics(w, topics.data(), topics.size())));
  bool found = false;
  for (const auto &t : topics) found |= !std::strcmp(t.name, "/arm/other");
  CHECK(found);
  rs_close(w);
  std::puts("PASS");
}

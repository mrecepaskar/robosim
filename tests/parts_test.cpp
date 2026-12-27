// A model taken apart: its tree, the forms of its parts, parts added and removed; and pushes and messages sent to the running world.
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

#include <gz/msgs/twist.pb.h>
#include <gz/transport/Node.hh>

#include "robosim/core.h"

static char err[512];
#define CHECK(ok) \
  do { if (!(ok)) { std::fprintf(stderr, "FAIL line %d: %s (%s)\n", __LINE__, #ok, err); std::exit(1); } } while (0)

static std::string Made(const std::function<size_t(char *, size_t)> &make) {
  *err = 0;
  std::string out(make(nullptr, 0) + 1, 0);
  if (out.size() > 1) make(out.data(), out.size());
  out.pop_back();
  return out;
}
static std::vector<rs_part> Parts(const std::string &sdf) {
  std::vector<rs_part> all(rs_parts(sdf.c_str(), nullptr, 0, err, sizeof err));
  rs_parts(sdf.c_str(), all.data(), all.size(), err, sizeof err);
  return all;
}
static const rs_part *Find(const std::vector<rs_part> &all, const char *kind, const char *name) {
  for (const auto &p : all) if (!std::strcmp(p.kind, kind) && !std::strcmp(p.name, name)) return &p;
  return nullptr;
}
static std::vector<rs_setting> Form(const std::string &sdf, const char *path) {
  std::vector<rs_setting> all(rs_part_settings(sdf.c_str(), path, nullptr, 0, err, sizeof err));
  rs_part_settings(sdf.c_str(), path, all.data(), all.size(), err, sizeof err);
  return all;
}
static std::string PathOf(const std::string &sdf, const char *part, const char *name) {
  for (const auto &s : Form(sdf, part)) if (!std::strcmp(s.name, name)) return s.path;
  for (const auto &s : Form(sdf, part)) std::fprintf(stderr, "%s = %s\n", s.name, s.value);
  std::fprintf(stderr, "no %s\n", name);
  CHECK(false);
  return "";
}
static std::string ValueOf(const std::string &sdf, const char *part, const char *name) {
  for (const auto &s : Form(sdf, part)) if (!std::strcmp(s.name, name)) return s.value;
  return "(none)";
}
static std::string With(const std::string &sdf, const char *part, const char *name, const char *value) {
  const std::string path = PathOf(sdf, part, name);
  return Made([&](char *o, size_t n) { return rs_set_setting(sdf.c_str(), path.c_str(), value, o, n, err, sizeof err); });
}
static std::string Add(const std::string &sdf, const char *path, const char *part) {
  return Made([&](char *o, size_t n) { return rs_add_part(sdf.c_str(), path, part, o, n, err, sizeof err); });
}
static std::string Remove(const std::string &sdf, const char *path) {
  return Made([&](char *o, size_t n) { return rs_remove_part(sdf.c_str(), path, o, n, err, sizeof err); });
}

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
  std::string text = Made([&](char *o, size_t n) { return rs_model_sdf(w, arm, o, n, err, sizeof err); });

  auto parts = Parts(text);
  for (const auto &p : parts) std::printf("%-8s %-10s %s (%s) in %d\n", p.path, p.kind, p.name, p.detail, p.parent);
  const rs_part *upper = Find(parts, "link", "upper"), *shoulder = Find(parts, "joint", "shoulder");
  CHECK(upper && upper->parent == -1 && shoulder && !std::strcmp(shoulder->detail, "revolute"));
  const rs_part *imu = Find(parts, "sensor", "imu");
  CHECK(imu && &parts[imu->parent] == upper);
  const std::string link = upper->path, joint = shoulder->path, sensor = imu->path;

  // A form has what the text leaves out, too, and only what goes with the kind of the part.
  CHECK(ValueOf(text, joint.c_str(), "type") == "revolute" && ValueOf(text, joint.c_str(), "axis.dynamics.friction") != "(none)");
  CHECK(ValueOf(text, sensor.c_str(), "imu.angular_velocity.x.noise.mean") != "(none)" && ValueOf(text, sensor.c_str(), "camera.horizontal_fov") == "(none)");
  for (const auto &s : Form(text, sensor.c_str())) CHECK(std::strncmp(s.name, "lidar", 5) && std::strncmp(s.name, "camera", 6));
  CHECK(PathOf(text, "", "self_collide").find('+') != std::string::npos || !ValueOf(text, "", "self_collide").empty());

  // Another name of a link goes into the joints as well.
  std::string now = With(text, link.c_str(), "name", "boom");
  CHECK(!now.empty() && Find(Parts(now), "link", "boom") && ValueOf(now, joint.c_str(), "child") == "boom");
  CHECK(With(text, link.c_str(), "name", "post").empty() && std::strstr(err, "already"));

  // A new part, with what it leaves out set afterwards.
  now = Add(text, link.c_str(), "<visual name='ball'><geometry><sphere><radius>0.2</radius></sphere></geometry></visual>");
  CHECK(!now.empty() && Parts(now).size() == parts.size() + 1);
  parts = Parts(now);
  std::string ball = Find(parts, "visual", "ball")->path;
  CHECK(ValueOf(now, ball.c_str(), "geometry") == "sphere" && ValueOf(now, ball.c_str(), "material.diffuse") == "");
  now = With(now, ball.c_str(), "material.diffuse", "1 0 0 1");
  CHECK(!now.empty() && ValueOf(now, ball.c_str(), "material.diffuse") == "1 0 0 1");
  now = With(now, ball.c_str(), "geometry", "box");
  CHECK(!now.empty() && ValueOf(now, ball.c_str(), "geometry.box.size") == "1 1 1" && ValueOf(now, ball.c_str(), "geometry.sphere.radius") == "(none)");
  now = Add(now, link.c_str(), "<visual name='ball'><geometry><box/></geometry></visual>");
  CHECK(Find(Parts(now), "visual", "ball_2"));
  CHECK(Add(text, link.c_str(), "<link name='x'/>").empty() && std::strstr(err, "cannot hold"));
  CHECK(Add(text, "", "<link name='x'").empty() && *err);
  now = Add(now, link.c_str(), "<collision name='hull'><geometry><cylinder><radius>0.1</radius><length>0.3</length></cylinder></geometry></collision>");
  CHECK(!now.empty());
  const std::string copy = Made([&](char *o, size_t n) { return rs_part_sdf(now.c_str(), sensor.c_str(), o, n, err, sizeof err); });
  CHECK(copy.find("<sensor") == 0 && Find(Parts(Add(now, link.c_str(), copy.c_str())), "sensor", "imu_2"));

  // With a link go its joints; what is left can live in the world.
  const std::string less = Remove(now, link.c_str());
  CHECK(!less.empty() && !Find(Parts(less), "link", "upper") && !Find(Parts(less), "joint", "shoulder"));
  CHECK(rs_remove(w, arm, err, sizeof err) == 0);
  const rs_pose at{{0, 1, 0}, {1, 0, 0, 0}};
  arm = rs_spawn(w, now.c_str(), "arm", &at, err, sizeof err);
  CHECK(arm);

  // The shapes of its collisions.
  rs_frames(w, arm, nullptr, 0);
  rs_step(w, 1);
  std::vector<rs_frame> frames(rs_frames(w, arm, nullptr, 0));
  rs_frames(w, arm, frames.data(), frames.size());
  int shapes = 0;
  for (const auto &f : frames) shapes += f.kind == RS_FRAME_COLLISION && f.shape == RS_SHAPE_CYLINDER && f.size[0] == 0.1 && f.size[1] == 0.3;
  CHECK(shapes > 0);

  // What only this simulator knows stays in the text of a model, also after a change and in a copy of the copy.
  const rs_pose aside{{20, 0, 1}, {1, 0, 0, 0}};
  rs_id packed = rs_spawn(w, "<sdf version='1.9'><model name='packed'><link name='l'><sensor name='eye' type='camera'><camera><image><width>32</width><height>24</height></image></camera>"
    "<robosim:optics f_number='2.8' iso='320'/></sensor></link><robosim:battery cells='7' capacity='5'/><robosim:radio profile='esp32c5_6m'/></model></sdf>",
    nullptr, &aside, err, sizeof err);
  CHECK(packed);
  for (const char *name : {"packed_a", "packed_b"}) {
    text = Made([&](char *o, size_t n) { return rs_model_sdf(w, packed, o, n, err, sizeof err); });
    for (const char *kept : {"<robosim:battery", "<robosim:radio", "<robosim:optics", "2.8", "320"}) CHECK(text.find(kept) != std::string::npos);
    parts = Parts(text);
    text = Add(With(text, Find(parts, "link", "l")->path, "inertial.mass", "2"), Find(parts, "link", "l")->path, "<visual name='ball'><geometry><sphere/></geometry></visual>");
    CHECK(!text.empty());
    packed = rs_spawn(w, text.c_str(), name, &aside, err, sizeof err);
    CHECK(packed);
    rs_step(w, 5);
    char pack[2048];
    CHECK(rs_tell(w, "battery", (std::string("model=") + name).c_str(), pack, sizeof pack) == 0 && std::strstr(pack, "cells=7"));
  }

  // A push: a kilogram, ten newtons for a second.
  const rs_pose up{{50, 0, 30}, {1, 0, 0, 0}};
  const rs_id ball_model = rs_spawn(w, "<sdf version='1.9'><model name='pushed'><link name='l'><gravity>false</gravity><inertial><pose>0.3 0 0 0 0 0</pose><mass>1</mass>"
    "<inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial></link></model></sdf>", nullptr, &up, err, sizeof err);
  CHECK(ball_model);
  char answer[2048];
  const double step = rs_step_size_ns(w) * 1e-9;
  rs_step(w, 1);
  CHECK(rs_tell(w, "push", "model=pushed force=0,10,0 seconds=1", answer, sizeof answer) == 0 && std::strstr(answer, "pushes=1"));
  rs_step(w, static_cast<uint32_t>(2 / step));
  double v[3], turn[3];
  CHECK(rs_velocity(w, ball_model, v, turn) == 0);
  std::printf("after the push %.3f m/s, turning %.4f\n", v[1], turn[2]);
  CHECK(std::fabs(v[1] - 10) < 0.3 && std::fabs(turn[2]) < 0.01);  // at the centre of mass: it does not turn
  CHECK(rs_tell(w, "push", "", answer, sizeof answer) == 0 && std::strstr(answer, "pushes=0"));
  CHECK(rs_tell(w, "push", "model=pushed torque=0,0,2 seconds=0", answer, sizeof answer) == 0);
  rs_step(w, static_cast<uint32_t>(1 / step));
  CHECK(rs_tell(w, "push", "model=pushed stop", answer, sizeof answer) == 0 && std::strstr(answer, "pushes=0"));
  rs_velocity(w, ball_model, v, turn);
  CHECK(std::fabs(turn[2] - 2) < 0.1);
  CHECK(rs_tell(w, "push", "model=pushed force=1,2", answer, sizeof answer) != 0);

  // Messages.
  CHECK(rs_tell(w, "publish", "type=Twist", answer, sizeof answer) == 0 && std::strstr(answer, "linear { x: 0 y: 0 z: 0 }"));
  gz::transport::Node node;
  std::atomic<double> heard{0};
  std::function<void(const gz::msgs::Twist &)> hear = [&](const gz::msgs::Twist &m) { heard = m.linear().x(); };
  CHECK(node.Subscribe("/there", hear));
  CHECK(rs_tell(w, "publish", "topic=/there type=gz.msgs.Twist message=\"linear { x: 3 }\"", answer, sizeof answer) == 0);
  for (int i = 0; i < 100 && heard == 0; ++i) rs_step(w, 10);
  CHECK(heard == 3);
  CHECK(rs_tell(w, "publish", "topic=/there type=gz.msgs.Twist message=\"linaer { x: 3 }\"", answer, sizeof answer) != 0 && std::strstr(answer, "linaer"));
  rs_close(w);
  std::puts("ok");
  return 0;
}

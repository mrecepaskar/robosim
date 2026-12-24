// Contacts, frames, masses, and the numbers of messages over time.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>

#include "robosim/core.h"

static char err[512];
#define CHECK(ok) \
  do { if (!(ok)) { std::fprintf(stderr, "FAIL line %d: %s (%s)\n", __LINE__, #ok, err); std::exit(1); } } while (0)
static bool Near(double a, double b, double by) { return std::fabs(a - b) <= by; }
static void Rest() { std::this_thread::sleep_for(std::chrono::milliseconds(20)); }

static rs_world *w;

static rs_id Model(const char *name) {
  std::vector<rs_entity> all(rs_entities(w, nullptr, 0));
  rs_entities(w, all.data(), all.size());
  for (const auto &e : all) if (!e.parent && !std::strcmp(e.name, name)) return e.id;
  CHECK(!name);
  return 0;
}
static std::vector<rs_contact> Contacts() {
  std::vector<rs_contact> all(rs_contacts(w, nullptr, 0));
  all.resize(std::min(all.size(), rs_contacts(w, all.data(), all.size())));
  return all;
}
// The force that `on` gets from `from`, upwards.
static double Force(rs_id on, rs_id from, int *points = nullptr) {
  double sum = 0;
  if (points) *points = 0;
  for (const auto &c : Contacts()) {
    if (c.models[0] == on && c.models[1] == from) sum += c.force[2];
    else if (c.models[1] == on && c.models[0] == from) sum -= c.force[2];
    else continue;
    if (points) ++*points;
  }
  return sum;
}
static rs_frame Frame(rs_id model, int kind, const char *name) {
  std::vector<rs_frame> all(rs_frames(w, model, nullptr, 0));
  rs_frames(w, model, all.data(), all.size());
  for (const auto &f : all) if (f.kind == kind && !std::strcmp(f.name, name)) return f;
  std::fprintf(stderr, "no frame %s\n", name);
  CHECK(false);
  return {};
}
static std::vector<rs_sample> Samples(rs_view *v, const char *name) {
  std::vector<rs_sample> all(rs_view_samples(v, name, nullptr, 0));
  all.resize(std::min(all.size(), rs_view_samples(v, name, all.data(), all.size())));
  return all;
}

int main(int argc, char **argv) {
  CHECK(argc == 3);
  const rs_config c{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  w = rs_open(&c, err, sizeof err);
  CHECK(w);
  const rs_id ground = Model("ground"), lower = Model("lower"), upper = Model("upper"), arm = Model("arm");

  // Contacts. The weight goes down through the pile.
  rs_step(w, 250);
  CHECK(Contacts().empty());
  rs_watch_contacts(w, 1);
  rs_step(w, 250);
  int points = 0;
  double f = Force(upper, lower, &points);
  std::printf("upper on lower: %d points, %.2f N\n", points, f);
  CHECK(points >= 3 && Near(f, 2 * 9.8, 0.3));
  f = Force(lower, ground, &points);
  std::printf("lower on ground: %d points, %.2f N\n", points, f);
  CHECK(points >= 3 && Near(f, 7 * 9.8, 0.7));
  for (const auto &one : Contacts()) {
    const double up = one.normal[2] * (one.models[0] == upper || one.models[1] == ground ? 1 : -1);
    CHECK(Near(up, 1, 1e-3) && Near(one.point[0], 2, 0.3) && one.depth > -1e-6 && one.depth < 0.01);
  }
  // A body that comes later is watched as well.
  const rs_pose there{{-3, 0, 0.1}, {1, 0, 0, 0}};
  const rs_id later = rs_spawn(w, "<sdf version='1.9'><model name='later'><link name='l'><inertial><mass>1</mass><inertia><ixx>.01</ixx><iyy>.01</iyy><izz>.01</izz></inertia></inertial>"
    "<collision name='c'><geometry><box><size>.2 .2 .2</size></box></geometry></collision></link></model></sdf>", nullptr, &there, err, sizeof err);
  CHECK(later);
  rs_step(w, 250);
  CHECK(Near(Force(later, ground), 9.8, 0.2));
  // Removed while it touches the ground and the world stands; then others come and go.
  CHECK(rs_remove(w, later, err, sizeof err) == 0);
  rs_step(w, 0);
  const char *const guest = "<sdf version='1.9'><model name='guest'><link name='l'><inertial><mass>1</mass><inertia><ixx>.01</ixx><iyy>.01</iyy><izz>.01</izz></inertia></inertial>"
    "<collision name='c'><geometry><box><size>.2 .2 .2</size></box></geometry></collision></link></model></sdf>";
  for (int i = 0; i < 5; ++i) {
    const rs_id one = rs_spawn(w, guest, nullptr, &there, err, sizeof err);
    CHECK(one);
    rs_step(w, i % 2 ? 100 : 0);
    CHECK(rs_remove(w, one, err, sizeof err) == 0);
  }
  rs_step(w, 250);
  CHECK(Near(Force(upper, lower), 2 * 9.8, 0.3));  // the others are still watched
  rs_watch_contacts(w, 0);
  rs_step(w, 2);
  CHECK(Contacts().empty());

  // Frames. The arm is turned by a quarter, so its x is the world's y.
  rs_frames(w, arm, nullptr, 0);
  rs_step(w, 1);
  const rs_frame post = Frame(arm, RS_FRAME_LINK, "post"), shoulder = Frame(arm, RS_FRAME_JOINT, "shoulder"), fixed = Frame(arm, RS_FRAME_JOINT, "fixed"),
                 mass = Frame(arm, RS_FRAME_MASS, "upper"), link = Frame(arm, RS_FRAME_LINK, "upper");
  Frame(arm, RS_FRAME_SENSOR, "imu");
  CHECK(Near(post.pose.p[1], 1, 1e-3) && Near(post.pose.p[2], 0.6, 1e-3) && Near(post.pose.q[3], std::sqrt(0.5), 1e-3));
  CHECK(Near(shoulder.pose.p[0], 0, 2e-3) && Near(shoulder.pose.p[1], 1, 2e-3) && Near(shoulder.pose.p[2], 1.1, 2e-3));
  CHECK(shoulder.axis[1] == 1 && shoulder.axis[0] == 0 && fixed.axis[1] == 0);
  CHECK(Near(mass.mass, 1.2, 1e-9));
  double away = 0;
  for (int k = 0; k < 3; ++k) away += std::pow(mass.pose.p[k] - link.pose.p[k], 2);
  CHECK(Near(std::sqrt(away), 0.1, 1e-3));
  double size[3] = {mass.size[0], mass.size[1], mass.size[2]};
  std::sort(size, size + 3);
  std::printf("the box of the arm's inertia: %.3f %.3f %.3f\n", size[0], size[1], size[2]);
  CHECK(Near(size[2], 0.4, 0.01) && Near(size[0], 0.05, 0.002) && Near(size[1], 0.05, 0.002));

  // Curves. The arm swings; its speed is the change of its place.
  rs_view *v = rs_view_open(w, "/arm/joints", err, sizeof err);
  CHECK(v);
  for (int i = 0; i < 100 && !rs_view_read(v)->number_count; ++i) rs_step(w, 1), Rest();
  const rs_view_data *d = rs_view_read(v);
  const char *place = nullptr, *speed = nullptr;
  static std::string names[2];
  for (size_t i = 0; i < d->number_count; ++i) {
    const std::string name = d->numbers[i].name;
    if (name == "joint[shoulder].axis1.position") place = (names[0] = name).c_str();
    if (name == "joint[shoulder].axis1.velocity") speed = (names[1] = name).c_str();
  }
  if (!place) for (size_t i = 0; i < d->number_count; ++i) std::fprintf(stderr, "%s\n", d->numbers[i].name);
  CHECK(place && speed);
  CHECK(!rs_view_samples(v, place, nullptr, 0));
  rs_view_keep(v, place, 1), rs_view_keep(v, speed, 1);
  for (int i = 0; i < 250; ++i) rs_step(w, 1), std::this_thread::sleep_for(std::chrono::microseconds(500));
  Rest();
  const auto at = Samples(v, place), fast = Samples(v, speed);
  std::printf("%zu samples over %.3f s\n", at.size(), at.empty() ? 0 : at.back().time - at.front().time);
  CHECK(at.size() == 250 && fast.size() == 250 && Near(at.back().time - at.front().time, 0.996, 1e-6));
  double worst = 0, most = 0;
  for (size_t i = 1; i < at.size(); ++i) {
    worst = std::max(worst, std::fabs((at[i].value - at[i - 1].value) / 0.004 - fast[i].value));
    most = std::max(most, std::fabs(fast[i].value));
  }
  std::printf("fastest %.2f rad/s, farthest from the change of place %.4f\n", most, worst);
  CHECK(most > 1 && worst < 0.02 * most);
  rs_sample last[3];
  CHECK(rs_view_samples(v, place, last, 3) == 250 && last[2].time == at.back().time && last[0].time == at[247].time);
  rs_view_keep(v, place, 0);
  CHECK(!rs_view_samples(v, place, nullptr, 0) && rs_view_samples(v, speed, nullptr, 0));
  rs_view_close(v);

  // Lists go by their names, angles are there in degrees.
  gz::transport::Node node;
  auto pub = node.Advertise<gz::msgs::Pose_V>("/test/poses");
  v = rs_view_open(w, "/test/poses", err, sizeof err);
  gz::msgs::Pose_V m;
  for (const char *name : {"a", "b"}) {
    auto *p = m.add_pose();
    p->set_name(name), p->mutable_position()->set_x(name[0]);
    p->mutable_orientation()->set_w(std::cos(0.25)), p->mutable_orientation()->set_z(std::sin(0.25));
  }
  for (int i = 0; i < 100 && !rs_view_read(v)->number_count; ++i) pub.Publish(m), Rest();
  d = rs_view_read(v);
  bool x = false, yaw = false;
  for (size_t i = 0; i < d->number_count; ++i) {
    x |= !std::strcmp(d->numbers[i].name, "pose[b].position.x") && d->numbers[i].value == 'b';
    yaw |= !std::strcmp(d->numbers[i].name, "pose[a].orientation.yaw") && Near(d->numbers[i].value, 28.6479, 1e-3);
  }
  CHECK(x && yaw);
  rs_view_close(v);
  rs_close(w);
  std::puts("PASS");
}

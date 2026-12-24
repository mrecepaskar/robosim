// Markers: made, changed, deleted, and gone after their lifetime.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <thread>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/marker.pb.h>
#include <gz/msgs/marker_v.pb.h>
#include <gz/transport/Node.hh>

#include "robosim/core.h"

#define CHECK(ok) \
  do { if (!(ok)) { std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #ok); std::exit(1); } } while (0)

using gz::msgs::Marker;
using Set = std::unique_ptr<const rs_marker_set, void (*)(const rs_marker_set *)>;

int main(int argc, char **argv) {
  CHECK(argc == 3);
  char err[512] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  rs_world *w = rs_open(&config, err, sizeof err);
  CHECK(w);
  gz::transport::Node node;
  const auto send = [&](const std::vector<Marker> &all) {
    gz::msgs::Marker_V request;
    for (const auto &m : all) *request.add_marker() = m;
    gz::msgs::Boolean reply;
    bool ok = false;
    CHECK(node.Request("/marker_array", request, 3000, reply, ok) && ok && reply.data());
  };
  const auto get = [&](uint64_t seen) { return Set(rs_markers(w, seen), rs_markers_free); };

  Set set = get(0);
  CHECK(set && set->count == 0 && !get(set->version));

  Marker box;
  box.set_ns("a"), box.set_id(7), box.set_type(Marker::BOX);
  box.mutable_scale()->set_x(2), box.mutable_scale()->set_y(1), box.mutable_scale()->set_z(0.5);
  box.mutable_pose()->mutable_position()->set_x(3), box.mutable_pose()->mutable_orientation()->set_w(1);
  box.mutable_material()->mutable_diffuse()->set_r(1), box.mutable_material()->mutable_diffuse()->set_a(0.5);
  box.set_parent("box");
  Marker line;
  line.set_ns("b"), line.set_id(1), line.set_type(Marker::LINE_STRIP), line.set_visibility(Marker::ALL);
  for (int i = 0; i < 4; ++i) line.add_point()->set_x(i);
  line.mutable_lifetime()->set_nsec(50'000'000);
  Marker text;
  text.set_ns("b"), text.set_id(2), text.set_type(Marker::TEXT), text.set_text("hello");
  send({box, line, text});
  set = get(0);
  CHECK(set && set->count == 3);
  const rs_marker b = set->markers[0], l = set->markers[1], t = set->markers[2];
  CHECK(b.kind == RS_MARKER_SOLID && b.point_count == 36 && b.scale[0] == 2 && b.pose.p[0] == 3 && b.color[3] == 0.5f && !b.for_all);
  rs_entity e[16];
  const size_t n = rs_entities(w, e, 16);
  bool parent = false;
  for (size_t i = 0; i < n; ++i) parent |= e[i].id == b.parent && !std::strcmp(e[i].name, "box");
  CHECK(parent);
  // All triangles look outwards: together they enclose one cubic metre.
  double volume = 0;
  for (size_t i = 0; i < 36; i += 3) {
    const float *p = b.points + 3 * i, *q = p + 3, *r = p + 6;
    volume += (p[0] * (q[1] * r[2] - q[2] * r[1]) + p[1] * (q[2] * r[0] - q[0] * r[2]) + p[2] * (q[0] * r[1] - q[1] * r[0])) / 6;
  }
  CHECK(std::fabs(volume - 1) < 1e-6);
  CHECK(l.kind == RS_MARKER_LINES && l.point_count == 6 && l.points[3] == 1 && l.points[6] == 1 && l.for_all && l.parent == 0);
  CHECK(t.kind == RS_MARKER_TEXT && !std::strcmp(t.text, "hello"));

  // Moved: the same marker with the same points.
  box.mutable_pose()->mutable_position()->set_x(4);
  send({box});
  const Set moved = get(set->version);
  CHECK(moved && moved->markers[0].id == b.id && moved->markers[0].shape == b.shape && moved->markers[0].pose.p[0] == 4);

  // The line lives for 50 ms of simulation.
  CHECK(!rs_step(w, 30) && !get(moved->version));
  CHECK(!rs_step(w, 30));
  const Set later = get(moved->version);
  CHECK(later && later->count == 2);

  Marker all;
  all.set_action(Marker::DELETE_ALL), all.set_ns("a");
  send({all});
  const Set rest = get(later->version);
  CHECK(rest && rest->count == 1 && rest->markers[0].kind == RS_MARKER_TEXT);

  // Every closed shape is as large as it should be, with its triangles outwards.
  const std::pair<Marker::Type, double> shapes[] = {{Marker::SPHERE, M_PI / 6}, {Marker::CYLINDER, M_PI / 4}, {Marker::CONE, M_PI / 12}, {Marker::CAPSULE, M_PI / 4 + M_PI / 6}};
  for (const auto &[type, expected] : shapes) {
    Marker m;
    m.set_ns("s"), m.set_id(1), m.set_type(type);
    send({m});
    const Set now = get(0);
    const rs_marker *s = nullptr;
    for (size_t i = 0; i < now->count; ++i)
      if (now->markers[i].kind == RS_MARKER_SOLID) s = &now->markers[i];
    CHECK(s);
    volume = 0;
    for (size_t i = 0; i < s->point_count; i += 3) {
      const float *p = s->points + 3 * i, *q = p + 3, *r = p + 6;
      volume += (p[0] * (q[1] * r[2] - q[2] * r[1]) + p[1] * (q[2] * r[0] - q[0] * r[2]) + p[2] * (q[0] * r[1] - q[1] * r[0])) / 6;
    }
    std::printf("shape %d: %.4f of %.4f\n", type, volume, expected);
    CHECK(volume > 0.95 * expected && volume < expected);
  }
  rs_close(w);
  std::puts("marker: ok");
}

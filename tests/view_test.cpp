// Views of topics: text, images in several formats, and the points of a LiDAR where they truly are (tests/lidar.sdf).
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <thread>
#include <vector>

#include <gz/msgs/image.pb.h>
#include <gz/transport/Node.hh>

#include "robosim/core.h"

namespace {
int failures = 0;
void True(const std::string &what, bool ok) {
  std::printf("%-4s %s\n", ok ? "ok" : "FAIL", what.c_str());
  failures += !ok;
}
char err[512];
}  // namespace

int main(int, char **argv) {
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  rs_world *w = rs_open(&config, err, sizeof err);
  if (!w) return std::printf("%s\n", err), 1;
  const auto wait = [&](const std::function<bool()> &done) {
    for (int i = 0; i < 300 && !done(); ++i) {
      for (int k = 0; k < 10; ++k) rs_step(w, 1);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return done();
  };
  const auto topic = [&](const std::string &name) {
    std::vector<rs_topic> topics(rs_topics(w, nullptr, 0) + 8);
    topics.resize(std::min(topics.size(), rs_topics(w, topics.data(), topics.size())));
    for (const auto &t : topics)
      if (name == t.name) return std::string(t.type);
    return std::string();
  };
  True("the list has the clock", wait([&] { return topic("/clock") == "gz.msgs.Clock"; }));
  True("the list has the LiDAR", wait([&] { return topic("/around") == "gz.msgs.LaserScan"; }));

  rs_view *clock = rs_view_open(w, "/clock", err, sizeof err);
  True("nothing before the first message", rs_view_read(clock)->kind == RS_VIEW_NOTHING);
  True("text", wait([&] { const auto *d = rs_view_read(clock); return d->kind == RS_VIEW_TEXT && std::strstr(d->text, "sim {"); }));
  True("a rate", wait([&] { return rs_view_read(clock)->rate > 10; }));
  rs_view_close(clock);

  rs_view *lidar = rs_view_open(w, "/around", err, sizeof err);
  True("points", wait([&] { return rs_view_read(lidar)->kind == RS_VIEW_POINTS; }));
  const rs_view_data *d = rs_view_read(lidar);
  std::printf("%s, %zu points\n", d->text, d->point_count);
  // Each of them has to lie on something that is drawn, seen from half a metre above or beside.
  size_t lie = 0;
  for (size_t i = 0; i < d->point_count; ++i) {
    bool on = false;
    for (int axis = 0; axis < 3; ++axis)
      for (int side : {-1, 1}) {
        double from[3] = {d->points[3 * i], d->points[3 * i + 1], d->points[3 * i + 2]}, way[3] = {0, 0, 0};
        from[axis] += 0.5 * side, way[axis] = -side;
        rs_hit hit;
        on |= rs_raycast(w, from, way, 5, &hit) > 0 && std::fabs(hit.distance - 0.5) < 1e-3;
      }
    lie += on;
  }
  True("all points lie on surfaces: " + std::to_string(lie), d->point_count >= 8 && lie == d->point_count);
  rs_view_close(lidar);

  gz::transport::Node node;
  auto publisher = node.Advertise<gz::msgs::Image>("/picture");
  rs_view *picture = rs_view_open(w, "/picture", err, sizeof err);
  gz::msgs::Image image;
  image.set_width(2), image.set_height(1);
  const auto shown = [&](int r0, int r1, int g1, int b1) {
    return wait([&] {
      publisher.Publish(image);
      const auto *p = rs_view_read(picture);
      return p->kind == RS_VIEW_IMAGE && p->width == 2 && p->height == 1 && p->rgba[0] == r0 && p->rgba[4] == r1 && p->rgba[5] == g1 && p->rgba[6] == b1 && p->rgba[7] == 255;
    });
  };
  image.set_pixel_format_type(gz::msgs::RGB_INT8), image.set_data(std::string("\x01\x02\x03\x04\x05\x06", 6));
  True("RGB", shown(1, 4, 5, 6));
  image.set_pixel_format_type(gz::msgs::BGR_INT8);
  True("BGR", shown(3, 6, 5, 4));
  const float depth[2] = {2, INFINITY}, two[2] = {1, 3};
  image.set_pixel_format_type(gz::msgs::R_FLOAT32), image.set_data(depth, sizeof depth);
  True("depth out of range is white", shown(0, 255, 255, 255));
  image.set_data(two, sizeof two);
  True("depth from black to white", shown(0, 255, 255, 255));
  image.set_data("x");
  True("a broken image is only text", wait([&] { publisher.Publish(image); return rs_view_read(picture)->kind == RS_VIEW_TEXT; }));
  rs_view_close(picture);
  True("a wrong topic is refused", !rs_view_open(w, "not a topic", err, sizeof err));
  rs_close(w);
  return failures != 0;
}

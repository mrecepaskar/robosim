// A host draws perfect images; the core makes those of the real lens, with noise, and point clouds.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

#include <gz/msgs/camera_info.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/pointcloud_packed.pb.h>
#include <gz/transport/Node.hh>

#include "robosim/core.h"

#define CHECK(ok) \
  do { if (!(ok)) { std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #ok); std::exit(1); } } while (0)

// What a camera at the origin sees of a slanted wall whose colour tells the place on it.
void Draw(rs_world *w, const rs_camera &c, bool flat) {
  const double f = c.width / (2 * std::tan(c.horizontal_fov / 2));
  std::vector<uint8_t> rgb;
  std::vector<float> depth;
  for (uint32_t v = 0; v < c.height; ++v)
    for (uint32_t u = 0; u < c.width; ++u) {
      const double x = (u + 0.5 - c.width / 2.0) / f, y = (v + 0.5 - c.height / 2.0) / f;
      for (const double value : {flat ? 100 : 128 + 60 * x, flat ? 100 : 128 + 60 * y, 100.0})
        rgb.push_back(static_cast<uint8_t>(std::lround(std::fmin(std::fmax(value, 0), 255))));
      depth.push_back(static_cast<float>(4 / (1 + 0.2 * x)));
    }
  char err[256] = "";
  if (c.color) CHECK(!rs_publish_image(w, c.id, RS_IMAGE_RGB8, 1000000000, rgb.data(), rgb.size(), err, sizeof err));
  if (c.depth) CHECK(!rs_publish_image(w, c.id, RS_IMAGE_DEPTH32F, 1000000000, depth.data(), depth.size() * 4, err, sizeof err));
}

int main(int argc, char **argv) {
  CHECK(argc == 3);
  char err[512] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  rs_world *w = rs_open(&config, err, sizeof err);
  if (!w) std::fprintf(stderr, "%s\n", err);
  CHECK(w);
  std::mutex mutex;
  gz::transport::Node node;
  gz::msgs::Image bent, deep, shifted, grey;
  gz::msgs::PointCloudPacked points;
  gz::msgs::CameraInfo info, moved;
  const auto image = [&](const char *topic, gz::msgs::Image &to) { node.Subscribe<gz::msgs::Image>(topic, [&](const auto &m) { std::lock_guard l(mutex); to = m; }); };
  image("/bent/image", bent), image("/bent/depth_image", deep), image("/shifted/image", shifted), image("/grey/image", grey);
  node.Subscribe<gz::msgs::PointCloudPacked>("/bent/points", [&](const auto &m) { std::lock_guard l(mutex); points = m; });
  node.Subscribe<gz::msgs::CameraInfo>("/bent/camera_info", [&](const auto &m) { std::lock_guard l(mutex); info = m; });
  node.Subscribe<gz::msgs::CameraInfo>("/shifted/camera_info", [&](const auto &m) { std::lock_guard l(mutex); moved = m; });
  std::this_thread::sleep_for(std::chrono::milliseconds(700));

  rs_camera cams[4];
  CHECK(rs_cameras(w, cams, 4) == 3);
  for (int i = 0; i < 3; ++i) {
    std::printf("%s: draw %u x %u, %.3f rad\n", cams[i].topic, cams[i].width, cams[i].height, cams[i].horizontal_fov);
    Draw(w, cams[i], !std::strcmp(cams[i].topic, "/grey/image"));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  std::lock_guard l(mutex);

  // Straight rays, bent with the numbers of the camera_info as ROS does it, must end in their pixel.
  CHECK(bent.width() == 320 && bent.height() == 240 && bent.data().size() == 320 * 240 * 3 && deep.width() == 320 && points.width() == 320);
  CHECK(info.width() == 320 && info.distortion().k(0) == -0.3 && info.distortion().k(1) == 0.1 && info.distortion().k(4) == -0.01);
  const double fx = info.intrinsics().k(0), k1 = -0.3, k2 = 0.1, k3 = -0.01, p1 = 0.002, p2 = -0.001;
  double worst_color = 0, worst_point = 0, worst_wall = 0;
  int empty = 0;
  for (int v = 0; v < 240; ++v)
    for (int u = 0; u < 320; ++u) {
      const auto pixel = [&](double x, double y) {
        const double r = x * x + y * y, f = 1 + r * (k1 + r * (k2 + r * k3));
        const double a = x * f + 2 * p1 * x * y + p2 * (r + 2 * x * x), b = y * f + p1 * (r + 2 * y * y) + 2 * p2 * x * y;
        return std::hypot(fx * a + 160 - u - 0.5, fx * b + 120 - v - 0.5);
      };
      const auto *c = reinterpret_cast<const uint8_t *>(bent.data().data()) + 3 * (v * 320 + u);
      if (!c[2]) { ++empty; continue; }
      worst_color = std::fmax(worst_color, pixel((c[0] - 128) / 60.0, (c[1] - 128) / 60.0));
      float p[3], d;
      std::memcpy(p, points.data().data() + 24 * (v * 320 + u), 12);
      std::memcpy(&d, deep.data().data() + 4 * (v * 320 + u), 4);
      CHECK(p[0] == d);
      worst_point = std::fmax(worst_point, pixel(-p[1] / p[0], -p[2] / p[0]));
      worst_wall = std::fmax(worst_wall, std::fabs(p[0] - 0.2 * p[1] - 4));  // the wall is x + 0.2 (-y) = 4
      CHECK(static_cast<uint8_t>(points.data()[24 * (v * 320 + u) + 18]) == c[0]);
    }
  // One step of colour is 1/60 of the focal length: 3.9 pixels.
  std::printf("empty pixels %d, off by at most: colour %.2f px, points %.4f px and %.4f m\n", empty, worst_color, worst_point, worst_wall);
  CHECK(empty == 0 && worst_color < 3.9 && worst_point < 0.01 && worst_wall < 0.01);

  CHECK(shifted.width() == 200 && moved.intrinsics().k(0) == 150 && moved.intrinsics().k(4) == 160 && moved.intrinsics().k(2) == 90 && moved.intrinsics().k(5) == 55);
  for (const auto &[u, v] : {std::pair{10, 10}, {190, 90}, {90, 55}}) {
    const auto *c = reinterpret_cast<const uint8_t *>(shifted.data().data()) + 3 * (v * 200 + u);
    CHECK(std::fabs(c[0] - 128 - 60 * (u + 0.5 - 90) / 150) < 1.1 && std::fabs(c[1] - 128 - 60 * (v + 0.5 - 55) / 160) < 1.1);
  }

  CHECK(grey.pixel_format_type() == gz::msgs::PixelFormatType::L_INT8 && grey.step() == 160 && grey.data().size() == 160 * 120);
  double sum = 0, square = 0;
  for (const char c : grey.data()) sum += static_cast<uint8_t>(c), square += static_cast<double>(static_cast<uint8_t>(c)) * static_cast<uint8_t>(c);
  const double mean = sum / (160 * 120), deviation = std::sqrt(square / (160 * 120) - mean * mean);
  std::printf("grey: mean %.2f, deviation %.2f\n", mean, deviation);
  CHECK(std::fabs(mean - 125.5) < 0.3 && std::fabs(deviation - 5.1) < 0.2);
  rs_close(w);
  std::puts("lens: ok");
}

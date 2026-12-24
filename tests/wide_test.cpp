// The host draws the sides of a cube whose colours tell the direction; every pixel of the
// fisheye image has to show the direction from which its lens takes light.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <mutex>
#include <thread>
#include <vector>

#include <gz/math/Quaternion.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/camera_info.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/transport/Node.hh>

#include "robosim/core.h"

static int failures;
static void True(const char *what, bool ok) {
  std::printf("%s %s\n", ok ? "ok  " : "FAIL", what);
  failures += !ok;
}

static bool Wait(const std::function<bool()> &done) {
  for (int i = 0; i < 100; ++i) {
    if (done()) return true;  // asked only once: that may answer a trigger
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  return false;
}

int main(int argc, char **argv) {
  if (argc != 3) return 2;
  char err[512] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  rs_world *w = rs_open(&config, err, sizeof err);
  if (!w) return std::printf("open failed: %s\n", err), 1;
  std::mutex mutex;
  std::map<std::string, gz::msgs::Image> images;
  gz::msgs::CameraInfo info;
  gz::transport::Node node;
  for (const char *topic : {"/fish", "/globe", "/click"})
    node.Subscribe<gz::msgs::Image>(topic, [&, topic](const auto &m) { std::lock_guard l(mutex); images[topic] = m; });
  node.Subscribe<gz::msgs::CameraInfo>("/camera_info", [&](const auto &m) { std::lock_guard l(mutex); if (m.width() == 400) info = m; });

  rs_camera cams[4];
  True("three cameras", rs_cameras(w, cams, 4) == 3);
  for (int i = 0; i < 3; ++i) {
    const rs_camera &c = cams[i];
    std::printf("%s: %u sides of %u, %.4f rad\n", c.topic, c.side_count, c.width, c.horizontal_fov);
    if (!std::strcmp(c.topic, "/click")) {
      auto trigger = node.Advertise<gz::msgs::Boolean>("/shoot");
      gz::msgs::Boolean yes;
      yes.set_data(true);
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      True("not wanted without a trigger", !rs_camera_wanted(w, c.id) && c.side_count == 0);
      trigger.Publish(yes);
      True("wanted after a trigger", Wait([&] { return rs_camera_wanted(w, c.id) != 0; }));
      True("only once", !rs_camera_wanted(w, c.id));
      continue;
    }
    True("wanted", Wait([&] { return rs_camera_wanted(w, c.id) != 0; }));
    const bool fish = !std::strcmp(c.topic, "/fish");
    True("sides", c.side_count == (fish ? 5 : 5) && c.width >= 128);
    const double f = c.width / (2 * std::tan(c.horizontal_fov / 2));
    for (uint32_t s = 0; s < c.side_count; ++s) {
      const gz::math::Quaterniond turn(c.sides[s][0], c.sides[s][1], c.sides[s][2], c.sides[s][3]);
      std::vector<uint8_t> rgb;
      for (uint32_t v = 0; v < c.width; ++v)
        for (uint32_t u = 0; u < c.width; ++u) {
          const auto d = turn.RotateVector(gz::math::Vector3d(1, -(u + 0.5 - c.width / 2.0) / f, -(v + 0.5 - c.width / 2.0) / f).Normalized());
          for (int k = 0; k < 3; ++k) rgb.push_back(static_cast<uint8_t>(std::lround(127.5 + 120 * d[k])));
        }
      True("side taken", !rs_publish_side(w, c.id, s, 1000000000, rgb.data(), rgb.size(), err, sizeof err));
    }
    True("image", Wait([&] { std::lock_guard l(mutex); return images.count(c.topic) > 0; }));
    std::lock_guard l(mutex);
    const auto &m = images[c.topic];
    const int width = static_cast<int>(m.width()), height = static_cast<int>(m.height());
    double worst = 0;
    int dark = 0, wrong_dark = 0;
    for (int i2 = 0; i2 < width * height; ++i2) {
      const double x = i2 % width + 0.5 - width / 2.0, y = i2 / width + 0.5 - height / 2.0, r = std::hypot(x, y) / (width / 2.0);
      const double t = fish ? r * 1.8 : 2 * std::atan(r * std::tan(0.5)), most = fish ? 1.8 : 3.1;
      const auto *p = reinterpret_cast<const uint8_t *>(m.data().data()) + 3 * i2;
      if (!p[0] && !p[1] && !p[2]) {
        ++dark, wrong_dark += t < most - 1e-3;
        continue;
      }
      const double a = std::atan2(y, x), want[3] = {std::cos(t), -std::sin(t) * std::cos(a), -std::sin(t) * std::sin(a)};
      for (int k = 0; k < 3; ++k) worst = std::max(worst, std::fabs(p[k] - (127.5 + 120 * want[k])));
    }
    std::printf("largest difference of a colour %.2f of 240, %d dark pixels\n", worst, dark);
    True("every pixel shows its direction", worst < 1.6 && !wrong_dark && (dark > 0) == fish);
  }
  True("camera_info", Wait([&] { std::lock_guard l(mutex); return info.width() == 400; }));
  True("equidistant lens in camera_info", info.distortion().model() == gz::msgs::CameraInfo::Distortion::EQUIDISTANT && info.distortion().k_size() == 4 &&
                                              std::fabs(info.distortion().k(0)) < 1e-3 && std::fabs(info.intrinsics().k(0) - 200 / 1.8) < 0.1);
  std::printf("focal %.3f, k %.5f %.5f %.5f %.5f\n", info.intrinsics().k(0), info.distortion().k(0), info.distortion().k(1), info.distortion().k(2), info.distortion().k(3));
  rs_close(w);
  return failures != 0;
}

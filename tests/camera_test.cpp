// Cameras are described by the core, and images given to it reach gz-transport.
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <gz/msgs/camera_info.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/transport/Node.hh>

#include "robosim/core.h"

#define CHECK(ok) \
  do { if (!(ok)) { std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #ok); std::exit(1); } } while (0)

template <typename F>
bool Wait(F &&done) {
  for (int i = 0; i < 100 && !done(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(50));
  return done();
}

int main(int argc, char **argv) {
  CHECK(argc == 3);
  char err[512] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  rs_world *w = rs_open(&config, err, sizeof err);
  if (!w) std::fprintf(stderr, "%s\n", err);
  CHECK(w);

  rs_camera cams[4];
  CHECK(rs_cameras(w, cams, 4) == 2);
  const rs_camera &eye = std::strstr(cams[0].topic, "eye") ? cams[0] : cams[1];
  const rs_camera &both = &eye == cams ? cams[1] : cams[0];
  CHECK(!std::strcmp(eye.topic, "/world/cams/model/rig/link/l/sensor/eye/image"));
  CHECK(eye.color && !eye.depth && eye.width == 64 && eye.height == 48 && eye.update_rate == 30);
  CHECK(!std::strcmp(both.topic, "/front/image"));
  CHECK(both.color && both.depth && both.depth_far == 9 && both.far_clip == 50);

  std::vector<rs_entity_pose> poses(rs_poses(w, nullptr, 0, nullptr));
  rs_poses(w, poses.data(), poses.size(), nullptr);
  bool placed = false;
  for (const auto &p : poses)
    if (p.id == eye.id) placed = std::fabs(p.pose.p[0] - 0.5) < 1e-9 && std::fabs(p.pose.p[2] - 1) < 1e-9;
  CHECK(placed);

  CHECK(!rs_camera_wanted(w, eye.id));
  gz::transport::Node node;
  std::mutex mutex;
  gz::msgs::Image image, depth;
  gz::msgs::CameraInfo info;
  std::atomic<int> got{0};
  const std::string base = "/world/cams/model/rig/link/l/sensor/eye/";
  node.Subscribe<gz::msgs::Image>(base + "image", [&](const auto &m) { std::lock_guard l(mutex); image = m; ++got; });
  node.Subscribe<gz::msgs::CameraInfo>(base + "camera_info", [&](const auto &m) { std::lock_guard l(mutex); info = m; ++got; });
  node.Subscribe<gz::msgs::Image>("/front/depth_image", [&](const auto &m) { std::lock_guard l(mutex); depth = m; ++got; });
  CHECK(Wait([&] { return rs_camera_wanted(w, eye.id) && rs_camera_wanted(w, both.id); }));

  std::vector<unsigned char> rgb(64 * 48 * 3, 7);
  rgb[0] = 200;
  std::vector<float> metres(32 * 24, 2.5f);
  const int64_t t = 3'250'000'000;
  std::thread([&] {
    CHECK(!rs_publish_image(w, eye.id, RS_IMAGE_RGB8, t, rgb.data(), rgb.size(), err, sizeof err));
    CHECK(!rs_publish_image(w, both.id, RS_IMAGE_DEPTH32F, t, metres.data(), metres.size() * 4, err, sizeof err));
  }).join();
  CHECK(Wait([&] { return got == 3; }));
  {
    std::lock_guard l(mutex);
    CHECK(image.width() == 64 && image.step() == 192 && image.data() == std::string(rgb.begin(), rgb.end()));
    CHECK(image.header().stamp().sec() == 3 && image.header().stamp().nsec() == 250000000);
    CHECK(std::fabs(info.intrinsics().k(0) - 32) < 1e-4 && info.intrinsics().k(2) == 32 && info.intrinsics().k(5) == 24);
    float first;
    std::memcpy(&first, depth.data().data(), 4);
    CHECK(first == 2.5f && depth.pixel_format_type() == gz::msgs::PixelFormatType::R_FLOAT32);
  }

  CHECK(rs_publish_image(w, eye.id, RS_IMAGE_DEPTH32F, t, rgb.data(), rgb.size(), err, sizeof err));
  CHECK(rs_publish_image(w, eye.id, RS_IMAGE_RGB8, t, rgb.data(), 5, err, sizeof err));
  CHECK(rs_publish_image(w, 999999, RS_IMAGE_RGB8, t, rgb.data(), rgb.size(), err, sizeof err));
  rs_close(w);
  std::puts("camera: ok");
}

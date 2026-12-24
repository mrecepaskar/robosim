// Ranges against known geometry, time stamps, rate and noise.
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/pointcloud_packed.pb.h>
#include <gz/transport/Node.hh>

#include "robosim/core.h"

#define CHECK(ok) \
  do { if (!(ok)) { std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #ok); std::exit(1); } } while (0)

int main(int argc, char **argv) {
  CHECK(argc == 3);
  char err[512] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  rs_world *w = rs_open(&config, err, sizeof err);
  if (!w) std::fprintf(stderr, "%s\n", err);
  CHECK(w);

  gz::transport::Node node;
  std::mutex mutex;
  std::vector<gz::msgs::LaserScan> scans, fast;
  std::vector<gz::msgs::PointCloudPacked> clouds;
  node.Subscribe<gz::msgs::LaserScan>("/around", [&](const auto &m) { std::lock_guard l(mutex); scans.push_back(m); });
  node.Subscribe<gz::msgs::PointCloudPacked>("/around/points", [&](const auto &m) { std::lock_guard l(mutex); clouds.push_back(m); });
  const auto run = [&](int ms) { for (int i = 0; i < ms; ++i) CHECK(!rs_step(w, 1)); std::this_thread::sleep_for(std::chrono::milliseconds(300)); };
  std::this_thread::sleep_for(std::chrono::milliseconds(700));
  run(1001);
  {
    std::lock_guard l(mutex);
    CHECK(scans.size() == 11 && clouds.size() == 11);  // now, then every 100 ms
    CHECK(scans[4].header().stamp().sec() == 0 && scans[4].header().stamp().nsec() == 400000000);
    const auto &s = scans.back();
    CHECK(s.world_pose().orientation().w() == 1);  // on the link, as in Gazebo, though the rig is turned
    CHECK(s.count() == 5 && s.vertical_count() == 3 && s.ranges_size() == 15);
    // The rig faces +y, so its angles -180, -90, 0, 90, 180 degrees look along -y, +x, +y, -x, -y.
    // The mesh is 4 m deep and 6 m high before its scale of 2, so its face is at 4 m
    // and also stops the rays that look up.
    const double level[5] = {4, 4, 5, 6, 4};
    for (int i = 0; i < 5; ++i) {
      std::printf("level %d: %.6f, down: %.6f, up: %.3f\n", i, s.ranges(5 + i), s.ranges(i), s.ranges(10 + i));
      CHECK(std::fabs(s.ranges(5 + i) - level[i]) < 1e-6);
      CHECK(std::fabs(s.ranges(i) - std::sqrt(2)) < 1e-6);
      const bool mesh = i == 0 || i == 4;
      CHECK(mesh ? std::fabs(s.ranges(10 + i) - 4 * std::sqrt(2)) < 1e-6 : std::isinf(s.ranges(10 + i)));
    }
    float p[3];
    std::memcpy(p, clouds.back().data().data() + 24 * 6, 12);  // level ray to the box, on the rig's right
    CHECK(std::fabs(p[0]) < 1e-5 && std::fabs(p[1] + 4) < 1e-5 && std::fabs(p[2]) < 1e-5);
  }

  // In fog with 10 m of visibility a range of 30 m shrinks to 4.6 m; the ball and the can are farther.
  rs_weather fog{10, 0, 0, 0, 0, 0}, clear{};
  CHECK(!rs_set_weather(w, &fog, err, sizeof err));
  run(100);
  {
    std::lock_guard l(mutex);
    const auto &s = scans.back();
    CHECK(std::fabs(s.ranges(6) - 4) < 1e-6 && std::isinf(s.ranges(7)) && std::isinf(s.ranges(8)) && std::fabs(s.ranges(9) - 4) < 1e-6);
  }
  CHECK(!rs_set_weather(w, &clear, err, sizeof err));
  node.Subscribe<gz::msgs::LaserScan>("/fast", [&](const auto &m) { std::lock_guard l(mutex); fast.push_back(m); });
  std::this_thread::sleep_for(std::chrono::milliseconds(700));
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < 1000; ++i) CHECK(!rs_step(w, 1));
  const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  {
    std::lock_guard l(mutex);
    std::printf("115200 rays at 10 Hz: 1 s of simulation in %.2f s, %zu scans\n", wall, fast.size());
    CHECK(fast.size() == 11);  // at once, then every 100 ms
    // Middle rows look at the box: 4 m, with 2 cm of noise.
    double sum = 0, square = 0;
    int n = 0;
    for (const auto &s : fast)
      for (int c = 440; c < 460; ++c) {
        const double a = -3.14159 + 2 * 3.14159 / 1799 * c + M_PI / 2, b = -0.4 + 0.8 / 63 * 32;
        const double e = s.ranges(32 * 1800 + c) - 4 / std::cos(a) / std::cos(b);
        sum += e, square += e * e, ++n;
      }
    const double mean = sum / n, dev = std::sqrt(square / n - mean * mean);
    std::printf("noise mean %.4f stddev %.4f\n", mean, dev);
    CHECK(std::fabs(mean) < 0.006 && std::fabs(dev - 0.02) < 0.005);
  }

  // Heavy snow: near flakes send some rays back, none from beyond what a flake can do.
  rs_weather snow{0, 0, 1, 0, 5, 1};
  CHECK(!rs_set_weather(w, &snow, err, sizeof err));
  fast.clear();
  for (int i = 0; i < 1000; ++i) CHECK(!rs_step(w, 1));
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  {
    std::lock_guard l(mutex);
    int early = 0, all = 0;
    double farthest = 0;
    for (const auto &s : fast)
      for (int row = 28; row < 36; ++row)
        for (int c = 440; c < 460; ++c) {
          const double r = s.ranges(row * 1800 + c);
          ++all;
          if (r < 3.8) ++early, farthest = std::max(farthest, r);
        }
    // exp(-0.0118 * 4) of the rays reach the box: 4.6 % do not, a little less without the last 20 cm.
    std::printf("snow: %d of %d rays come back early (%.2f %%)\n", early, all, 100.0 * early / all);
    CHECK(early > 0.03 * all && early < 0.06 * all);
  }
  rs_close(w);
  std::puts("lidar: ok");
}

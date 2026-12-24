// The Doppler velocity log on a boat with a known motion, above a bottom with a step. The rules
// for directions, signs and covariances were read off the messages of Gazebo's own sensor.
#include <cmath>
#include <cstdio>
#include <mutex>
#include <thread>
#include <vector>

#include <gz/msgs/dvl_velocity_tracking.pb.h>
#include <gz/transport/Node.hh>

#include "robosim/core.h"

static int failures;
static void Near(const char *what, double got, double want, double tolerance) {
  const bool ok = std::fabs(got - want) <= tolerance;
  std::printf("%s %s: %.5f, expected %.5f\n", ok ? "ok  " : "FAIL", what, got, want);
  failures += !ok;
}

int main(int argc, char **argv) {
  if (argc != 3) return 2;
  char err[512] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  rs_world *w = rs_open(&config, err, sizeof err);
  if (!w) return std::printf("open failed: %s\n", err), 1;
  std::mutex mutex;
  std::vector<gz::msgs::DVLVelocityTracking> got;
  gz::transport::Node node;
  node.Subscribe<gz::msgs::DVLVelocityTracking>("/dvl", [&](const gz::msgs::DVLVelocityTracking &m) {
    std::lock_guard lock(mutex);
    got.push_back(m);
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  rs_step(w, 4001);
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  std::lock_guard lock(mutex);
  Near("messages in 4 s", got.size(), 20, 1);
  if (got.empty()) return 1;
  const auto &m = got.back();
  Near("time", m.header().stamp().sec() + 1e-9 * m.header().stamp().nsec(), 4, 1e-6);
  // 1, 0.5, 0.2 m/s and 0.2 rad/s on the boat; the sensor lies 0.6 m ahead, turned by 0.3, and reports turned by 1.2 more.
  const double x = 1, y = 0.5 + 0.6 * 0.2, a = -0.3 + 1.2;
  Near("velocity x", m.velocity().mean().x(), x * std::cos(a) - y * std::sin(a), 0.004);
  Near("velocity y", m.velocity().mean().y(), x * std::sin(a) + y * std::cos(a), 0.004);
  Near("velocity z", m.velocity().mean().z(), 0.2, 0.002);
  Near("covariance x", m.velocity().covariance(0) * 1e7, 5, 1e-6);
  Near("covariance z", m.velocity().covariance(8) * 1e7, 1 / 1.2, 1e-6);
  Near("beams", m.beams_size(), 4, 0);
  Near("target", m.target().type(), gz::msgs::DVLTrackingTarget::DVL_TARGET_BOTTOM, 0);
  // The near edge of a cone of 2 degrees around 30; the step of 2 m lies under beams 1 and 3.
  const double height = 20 - 0.3 + 0.2 * 4;
  for (int i = 0; i < m.beams_size(); ++i) {
    Near("range", m.beams(i).range().mean(), (height - (i % 2 ? 0 : 2)) / std::cos(29 * M_PI / 180), 0.02);
    Near("locked", m.beams(i).locked(), 1, 0);
  }
  Near("beam 1, z", m.beams(0).velocity().mean().z(), 0.408, 0.004);
  Near("beam 2, y", m.beams(1).velocity().mean().y(), 0.153, 0.004);
  rs_close(w);
  return failures != 0;
}

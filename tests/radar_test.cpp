// The radar against balls with known places and speeds, seen from a radar that moves itself.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

#include <gz/msgs/pointcloud_packed.pb.h>
#include <gz/transport/Node.hh>

#include "robosim/core.h"

static int failures;
static void Near(const char *what, double got, double want, double tolerance) {
  const bool ok = std::fabs(got - want) <= tolerance;
  std::printf("%s %s: %.4f, expected %.4f\n", ok ? "ok  " : "FAIL", what, got, want);
  failures += !ok;
}

struct Echo {
  float x, y, z, velocity, rcs, snr;
};
static std::vector<Echo> Read(const gz::msgs::PointCloudPacked &m) {
  std::vector<Echo> all(m.data().size() / sizeof(Echo));
  std::memcpy(all.data(), m.data().data(), all.size() * sizeof(Echo));
  return all;
}

int main(int argc, char **argv) {
  if (argc != 3) return 2;
  char err[512] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  rs_world *w = rs_open(&config, err, sizeof err);
  if (!w) return std::printf("open failed: %s\n", err), 1;
  std::mutex mutex;
  std::vector<gz::msgs::PointCloudPacked> got;
  gz::transport::Node node;
  node.Subscribe<gz::msgs::PointCloudPacked>("/radar", [&](const gz::msgs::PointCloudPacked &m) {
    std::lock_guard lock(mutex);
    got.push_back(m);
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  rs_step(w, 1001);
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  std::vector<Echo> clear;
  {
    std::lock_guard lock(mutex);
    Near("messages in 1 s", got.size(), 10, 1);
    if (got.empty()) return 1;
    const auto &m = got.back();
    Near("time", m.header().stamp().sec() + 1e-9 * m.header().stamp().nsec(), 1, 1e-6);
    Near("fields", m.field_size(), 6, 0);
    Near("bytes for each point", m.point_step(), sizeof(Echo), 0);
    clear = Read(m);
  }
  // After a second the radar is at x = 5; a ball sends back from its front.
  struct Ball {
    const char *name;
    double x, y, vx, vy, factor;
  };
  const Ball balls[] = {{"stands", 32, 0.6, 0, 0, 1}, {"comes", 40, 20, -10, 0, 1}, {"crosses", 30, -17, 0, 3, 0.3}};
  Near("echoes", clear.size(), 3, 0);
  for (const Ball &b : balls) {
    const double x = b.x - 5, y = b.y, far = std::hypot(x, y);
    const Echo *best = nullptr;
    for (const Echo &e : clear)
      if (!best || std::hypot(e.x - x, e.y - y) < std::hypot(best->x - x, best->y - y)) best = &e;
    if (!best) break;
    std::printf("%s\n", b.name);
    const double section = 10 * std::log10(b.factor * M_PI);
    Near("  distance", std::hypot(best->x, best->y), far - 0.7, 0.3);
    Near("  direction", std::atan2(best->y, best->x), std::atan2(y, x), 0.004);
    Near("  height", best->z, 0, 0.1);
    Near("  speed", best->velocity, ((b.vx - 5) * x + b.vy * y) / far, 0.1);
    Near("  cross section, dBsm", best->rcs, section, 0.5);
    Near("  above the noise, dB", best->snr, 13 + best->rcs + 40 * std::log10(60 / std::hypot(best->x, best->y)), 0.05);
  }
  // The window draws the echoes where they are in the world.
  rs_view *view = rs_view_open(w, "/radar", err, sizeof err);
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  rs_step(w, 1);
  rs_step(w, 100);
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  const rs_view_data *seen = rs_view_read(view);
  Near("points in the window", seen->kind == RS_VIEW_POINTS ? seen->point_count : 0, 3, 0);
  double nearest = 1e9;
  for (size_t i = 0; i < seen->point_count && seen->kind == RS_VIEW_POINTS; ++i)
    nearest = std::min(nearest, std::hypot(seen->points[3 * i] - 31.3, seen->points[3 * i + 1] - 0.6));
  Near("the standing ball's place", nearest, 0, 0.3);
  std::printf("%s\n", seen->text);
  rs_view_close(view);
  // Fog as thick as milk changes nothing, heavy rain takes 1.13 * 50^0.72 dB for each km.
  rs_weather weather{};
  weather.visibility = 10;
  rs_set_weather(w, &weather, err, sizeof err);
  rs_step(w, 100);
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  {
    std::lock_guard lock(mutex);
    Near("echoes in fog", Read(got.back()).size(), 3, 0);
  }
  weather.visibility = 0, weather.rain = 50;
  rs_set_weather(w, &weather, err, sizeof err);
  rs_step(w, 100);
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  {
    std::lock_guard lock(mutex);
    const auto rain = Read(got.back());
    Near("echoes in rain", rain.size(), 3, 0);
    for (const Echo &e : rain) {
      const double far = std::hypot(e.x, e.y, e.z);
      Near("  lost to the rain, dB", 13 + e.rcs + 40 * std::log10(60 / far) - e.snr, 2 * far * 1.13e-3 * std::pow(50, 0.72), 0.02);
    }
  }
  rs_close(w);
  return failures != 0;
}

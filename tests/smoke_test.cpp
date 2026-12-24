// Smoke: how many particles, where, what a LiDAR sees of them, and commands from outside.
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include <gz/msgs/image.pb.h>
#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/particle_emitter.pb.h>
#include <gz/transport/Node.hh>

#include "robosim/core.h"

#define CHECK(ok) \
  do { if (!(ok)) { std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #ok); std::exit(1); } } while (0)

using Set = std::unique_ptr<const rs_particle_set, void (*)(const rs_particle_set *)>;

int main(int argc, char **argv) {
  CHECK(argc == 3);
  char err[512] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  rs_world *w = rs_open(&config, err, sizeof err);
  CHECK(w);
  gz::transport::Node node;
  std::mutex mutex;
  std::vector<double> ranges;
  std::atomic<int> scans{0};
  std::function<void(const gz::msgs::LaserScan &)> take = [&](const gz::msgs::LaserScan &m) {
    std::lock_guard lock(mutex);
    ranges.assign(m.ranges().begin(), m.ranges().end());
    ++scans;
  };
  CHECK(node.Subscribe("/scan", take));
  const auto get = [&](uint64_t seen) { return Set(rs_particles(w, seen), rs_particles_free); };
  const auto steps = [&](int n) { CHECK(rs_step(w, n) == 0); };
  std::this_thread::sleep_for(std::chrono::milliseconds(300));

  steps(1500);  // 6 s: as many are born as die
  Set set = get(0);
  CHECK(set && set->count == 2 && !get(set->version));
  const bool first = set->emitters[0].count > 0;
  const rs_emitter smoke = set->emitters[first ? 0 : 1], dust = set->emitters[first ? 1 : 0];
  CHECK(std::abs(static_cast<int>(smoke.count) - 150) <= 1 && dust.count == 0 && std::fabs(smoke.scatter - 0.4) < 1e-6);
  for (size_t i = 0; i < smoke.count; ++i) {
    const rs_particle &p = smoke.particles[i];
    const double age = p.age * 5;
    CHECK(std::hypot(p.p[0], p.p[1]) < 0.29 && p.p[2] >= 1 + 0.7 * age - 1e-3 && p.p[2] <= 1 + 1.1 * age + 1e-3);
    CHECK(std::fabs(p.size[0] - (0.4 + 0.35 * age)) < 1e-4 && p.color[0] >= 0.499 && p.color[0] <= 0.901);
    CHECK(i == 0 || p.age <= smoke.particles[i - 1].age);
  }

  // At most 40 % of the rays that go through come back from the smoke, the others from the wall.
  for (int i = 0; i < 100 && !scans; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(20));
  int middle = 0, side = 0, all = 0;
  {
    std::lock_guard lock(mutex);
    CHECK(ranges.size() == 201 * 21);
    for (size_t i = 0; i < ranges.size(); ++i) {
      const double angle = -0.2 + 0.4 * static_cast<double>(i % 201) / 200;
      const bool smoky = ranges[i] < 11;
      if (smoky) CHECK(ranges[i] > 4.4 && ranges[i] < 7.6);
      if (std::fabs(angle) < 0.03) middle += smoky, ++all;
      if (std::fabs(angle) > 0.19) side += smoky;
    }
  }
  std::printf("%d of %d rays through the middle met smoke, %d at the side\n", middle, all, side);
  CHECK(middle > 0.25 * all && middle < 0.45 * all && side == 0);

  // A depth camera at the same place, whose picture shows the wall alone.
  std::vector<float> depth;
  std::atomic<int> images{0};
  std::function<void(const gz::msgs::Image &)> look = [&](const gz::msgs::Image &m) {
    std::lock_guard lock(mutex);
    depth.resize(m.data().size() / 4);
    std::memcpy(depth.data(), m.data().data(), m.data().size());
    ++images;
  };
  CHECK(node.Subscribe("/depth", look));
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  rs_camera camera{};
  CHECK(rs_cameras(w, &camera, 1) == 1 && camera.depth);
  // How many pixels of some columns are nearer than the wall, and how many see nothing.
  struct Seen { double middle = 0, side = 0, none = 0, nearest = 1e9; };
  const auto picture = [&] {
    const std::vector<float> wall(640 * 480, 11.9f);
    const int before = images;
    const auto start = std::chrono::steady_clock::now();
    CHECK(!rs_publish_image(w, camera.id, RS_IMAGE_DEPTH32F, rs_sim_time_ns(w), wall.data(), 4 * wall.size(), err, sizeof err));
    const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    for (int i = 0; i < 100 && images == before; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(20));
    std::lock_guard lock(mutex);
    CHECK(images > before && depth.size() == wall.size());
    Seen s;
    for (int y = 200; y < 280; ++y)
      for (int x = 0; x < 640; ++x) {
        const float d = depth[y * 640 + x];
        if (!std::isfinite(d)) s.none += 1.0 / (80 * 640);
        if (d > 11.8f) continue;
        s.nearest = std::min<double>(s.nearest, d);
        if (x >= 300 && x < 340) s.middle += 1.0 / (80 * 40);
        if (x < 60) s.side += 1.0 / (80 * 60);
      }
    std::printf("depth: %.1f %% of the middle, %.1f %% of the side come early, %.1f %% see nothing, nearest %.2f m, %.0f ms\n", 100 * s.middle, 100 * s.side,
                100 * s.none, s.nearest, 1e3 * took);
    return s;
  };
  Seen s = picture();
  CHECK(s.middle > 0.25 && s.middle < 0.45 && s.side == 0 && s.none == 0 && s.nearest > 4.4);
  rs_weather snow{0, 0, 1, 0, 5, 1}, fog{10, 0, 0, 0, 0, 0}, clear{};
  CHECK(!rs_set_weather(w, &snow, err, sizeof err));
  steps(1);
  s = picture();
  CHECK(s.side > 0.03 && s.side < 0.12 && s.nearest < 1);
  CHECK(!rs_set_weather(w, &fog, err, sizeof err));
  steps(1);
  s = picture();
  CHECK(s.none > 0.5);
  CHECK(!rs_set_weather(w, &clear, err, sizeof err));
  steps(1);

  // Dust for one second, then none; again when asked again.
  auto dusty = node.Advertise<gz::msgs::ParticleEmitter>("/dust");
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  const auto count = [&] {
    set = get(0);
    size_t n = 0;
    for (size_t i = 0; i < set->count; ++i)
      if (set->emitters[i].id == dust.id) n = set->emitters[i].count;
    return n;
  };
  gz::msgs::ParticleEmitter on;
  on.mutable_emitting()->set_data(true);
  for (int round = 0; round < 2; ++round) {
    CHECK(count() == 0);
    CHECK(dusty.Publish(on));
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    steps(375);  // 1.5 s
    const size_t n = count();
    std::printf("dust: %zu\n", n);
    CHECK(n >= 49 && n <= 51);
    steps(500);
  }
  CHECK(count() == 0);

  rs_close(w);
  std::printf("smoke test passed\n");
}

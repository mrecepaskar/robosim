// Smoke: how many particles, where, what a LiDAR sees of them, and commands from outside.
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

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

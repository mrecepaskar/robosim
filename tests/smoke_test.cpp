// Smoke: how many particles, where, what a LiDAR sees of them, and commands from outside.
#include <algorithm>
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
#include <gz/msgs/twist.pb.h>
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
  CHECK(set && set->count == 4 && !get(set->version));
  // The smoke is the one that works; of the others the dust was made before the wheels.
  std::vector<rs_emitter> all_of(set->emitters, set->emitters + 3);
  std::sort(all_of.begin(), all_of.end(), [](const auto &a, const auto &b) { return a.count != b.count ? a.count > b.count : a.id < b.id; });
  const rs_emitter smoke = all_of[0], dust = all_of[1];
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

  // Dust of wheels: none while the thing stands, half of it at half the speed, and the wind takes it along.
  const auto water = [](const rs_emitter &e) { return e.count && std::fabs(e.particles[0].p[1] + 30) < 15; };
  const auto wheels = [&] {
    set = get(0);
    for (size_t i = 0; i < set->count; ++i)
      if (set->emitters[i].id != smoke.id && set->emitters[i].id != dust.id && !water(set->emitters[i])) return set->emitters[i];
    return rs_emitter{};
  };
  CHECK(wheels().id && wheels().count == 0);
  {  // The jet of a sprinkler, still without wind: it flies as a ball does, 8.8 m out in its second, and a quarter of a turn of it is in the air.
    set = get(0);
    double error = 0, first = NAN, last = NAN;
    size_t drops = 0;
    for (size_t i = 0; i < set->count; ++i) {
      const rs_emitter &e = set->emitters[i];
      if (!water(e)) continue;
      drops = e.count;
      for (size_t k = 0; k < e.count; ++k) {
        const double *p = e.particles[k].p, age = e.particles[k].age;
        error = std::max({error, std::fabs(std::hypot(p[0] + 40, p[1] + 30) - 10 * std::cos(0.5) * age), std::fabs(p[2] - 1 - 10 * std::sin(0.5) * age + 4.903 * age * age)});
        if (age > 0.05) last = std::atan2(p[1] + 30, p[0] + 40), first = std::isnan(first) ? last : first;
      }
    }
    std::printf("water: %zu drops, %.3f m beside a throw, turned by %.0f degrees\n", drops, error, 57.3 * std::remainder(last - first, 2 * M_PI));
    CHECK(drops > 190 && drops <= 201 && error < 0.03 && std::fabs(std::fabs(std::remainder(last - first, 2 * M_PI)) - 0.95 * M_PI / 2) < 0.06);
  }
  auto go = node.Advertise<gz::msgs::Twist>("/model/roller/cmd_vel");
  for (int i = 0; i < 100 && !go.HasConnections(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(20));
  gz::msgs::Twist slow;
  slow.mutable_linear()->set_x(1);
  rs_wind blow{};
  rs_get_wind(w, &blow);
  blow.speed = 5, blow.direction = 0, blow.turbulence = 0, blow.height = 10, blow.roughness = 0.03;
  CHECK(!rs_set_wind(w, &blow, err, sizeof err));
  go.Publish(slow);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  {  // What was worked before the world begins; the roller has not moved yet.
    rs_strip done[4];
    uint64_t version = 0;
    CHECK(rs_strips(w, done, 4, &version) == 2 && version);
    CHECK(done[0].makes == RS_STRIP_STUBBLE && std::fabs(done[0].width - 5.4) < 1e-6 && std::fabs(done[0].b[0] - 30) < 1e-6 && std::fabs(done[1].b[1] - 40) < 1e-6);
  }
  steps(1000);  // 4 s, of which particles live 2
  {  // Its tool, 2 m behind it, leaves one strip that grows with the way: 4 m at 1 m/s.
    rs_strip done[4];
    CHECK(rs_strips(w, done, 4, nullptr) == 3);
    const rs_strip &s = done[2];
    CHECK(s.makes == RS_STRIP_SOIL && std::fabs(s.width - 3) < 1e-6 && std::fabs(s.a[0] + 42) < 0.3 && std::fabs(s.a[1] - 9) < 0.1 && std::fabs(s.b[0] + 38) < 0.8);
  }
  {
    const rs_emitter e = wheels();
    double drift = 0;
    for (size_t i = 0; i < e.count; ++i) drift = std::max(drift, std::fabs(e.particles[i].p[1] - 9));
    std::printf("wheels: %u particles, the wind took them %.1f m\n", static_cast<unsigned>(e.count), drift);
    CHECK(e.count >= 20 && e.count <= 80 && drift > 1);
  }
  slow.mutable_linear()->set_x(0);
  go.Publish(slow);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  steps(1000);
  CHECK(wheels().count == 0);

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

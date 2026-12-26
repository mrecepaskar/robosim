// What moves has to move evenly in the pictures, live, from a recording and in a film, whatever the times of the
// pictures and of the steps are.
// usage: moments_test WORLD CONFIG FOLDER   (a world with a model named "ball" that falls)
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "../src/moments.hpp"
#include "robosim/core.h"

namespace {
int failures = 0;
void Below(const char *what, double value, double limit) {
  const bool ok = value <= limit;
  std::printf("%-4s %-78s %10.5f  (at most %g)\n", ok ? "ok" : "FAIL", what, value, limit);
  failures += !ok;
}

double Height(const std::vector<rs_entity_pose> &poses, rs_id id) {
  for (const auto &p : poses)
    if (p.id == id) return p.pose.p[2];
  return NAN;
}
std::vector<rs_entity_pose> At(rs_world *w, int64_t moment, int64_t *time) {
  std::vector<rs_entity_pose> poses(rs_poses_at(w, moment, nullptr, 0, nullptr));
  poses.resize(std::min(poses.size(), rs_poses_at(w, moment, poses.data(), poses.size(), time)));
  return poses;
}

// Sixty pictures a second of a falling ball: how far each is from the place where it has to be, in metres.
void Falls(const char *what, const char *world, const char *config, const char *record, int64_t want_step) {
  char err[512];
  rs_config c{RS_ABI_VERSION, world, config, record};
  rs_world *w = rs_open(&c, err, sizeof err);
  if (!w) return std::printf("FAIL %s\n", err), void(++failures);
  std::vector<rs_entity> entities(rs_entities(w, nullptr, 0));
  rs_entities(w, entities.data(), entities.size());
  rs_id ball = 0;
  for (const auto &e : entities)
    if (std::string(e.name) == "ball" && e.kind == RS_MODEL) ball = e.id;
  const double step = rs_step_size_ns(w) * 1e-9;
  Below((std::string(what) + ": length of a step is not that of the world (ns)").c_str(), std::abs(double(rs_step_size_ns(w) - want_step)), 0);
  double worst = 0, uneven = 0, start = NAN, last = NAN, before = NAN;
  int late = 0;
  for (int frame = 0; frame < 48; ++frame) {
    const int64_t moment = frame * int64_t{1'000'000'000} / 60 + 40'000'000;
    while (rs_sim_time_ns(w) < moment) rs_step(w, 1);
    int64_t time = 0;
    const double z = Height(At(w, moment, &time), ball), t = moment * 1e-9;
    late += time != moment;
    // Semi-implicit steps: after n of them it fell g h^2 n (n + 1) / 2; straight in between.
    const double n = std::floor(t / step + 1e-9), part = t / step - n;
    const auto fell = [&](double k) { return 9.8 * step * step * k * (k + 1) / 2; };
    const double wanted = -(fell(n) * (1 - part) + fell(n + 1) * part);
    if (std::isnan(start)) start = z - wanted;
    worst = std::max(worst, std::abs(z - wanted - start));
    // Falling adds the same way to every picture; what is more or less than that is a jump.
    if (!std::isnan(before)) uneven = std::max(uneven, std::abs((z - last) - (last - before) + 9.8 / 3600));
    before = last, last = z;
  }
  Below((std::string(what) + ": pictures that are not of the moment asked for").c_str(), late, 0);
  Below((std::string(what) + ": away from where it has to be (m)").c_str(), worst, 2e-4);
  Below((std::string(what) + ": jumps from picture to picture (m)").c_str(), uneven, 3e-4);
  rs_close(w);
}

// A window over a physics thread that wakes now early, now late, on a computer whose pictures take unequal times.
void Runs(const char *what, double rate, int64_t step, double frame, double noise, double hitch) {
  std::mt19937 dice(7);
  std::normal_distribution<double> some(0, 1);
  robosim::WindowClock clock;
  double wall = 0, last = -1, sum = 0, square = 0, behind = 0;
  int count = 0, back = 0, stood = 0;
  for (int i = 0; i < 1200; ++i) {
    const double passed = std::max(frame * 0.3, frame + noise * some(dice)) + (i == 700 ? hitch : 0);
    wall += passed;
    const int64_t latest = static_cast<int64_t>(std::max(0.0, wall * rate - 0.001 * std::abs(some(dice))) * 1e9) / step * step;
    const double now = clock.Next(passed, latest, step) * 1e-9;
    if (now * 1e9 > latest + 0.5) ++back;
    if (i > 120 && (i < 700 || i > 760)) {
      const double went = now - last;
      back += went < 0, stood += went <= 0;
      sum += went, square += went * went, ++count;
      behind = std::max(behind, latest * 1e-9 - now);
    }
    last = now;
  }
  const double mean = sum / count;
  Below((std::string(what) + ": unevenness of the motion").c_str(), std::sqrt(std::max(0.0, square / count - mean * mean)) / mean, 0.04);
  Below((std::string(what) + ": speed is wrong by").c_str(), std::abs(mean / (frame * rate) - 1), 0.02);
  Below((std::string(what) + ": pictures that go back, stand, or are ahead of the physics").c_str(), back + stood, 0);
  Below((std::string(what) + ": behind the last step (s of real time)").c_str(), behind / rate, 0.022 + 2 * step * 1e-9 / rate);
}
}  // namespace

int main(int argc, char **argv) {
  if (argc < 4) return 2;
  Runs("60 pictures, steps of 4 ms", 1, 4'000'000, 1 / 60.0, 0.0015, 0);
  Runs("60 pictures, steps of 1 ms", 1, 1'000'000, 1 / 60.0, 0.0015, 0);
  Runs("40 uneven pictures", 1, 4'000'000, 1 / 40.0, 0.003, 0);
  Runs("144 pictures, more than steps count", 1, 10'000'000, 1 / 144.0, 0.0005, 0);
  Runs("half the speed", 0.5, 4'000'000, 1 / 60.0, 0.0015, 0);
  Runs("five times as fast", 5, 4'000'000, 1 / 60.0, 0.0015, 0);
  Runs("a picture that hangs", 1, 4'000'000, 1 / 60.0, 0.0015, 0.4);

  {  // A pause shows the last step, and a world that begins again is followed.
    robosim::WindowClock clock;
    int64_t t = 0;
    for (int i = 0; i < 100; ++i) t = clock.Next(1 / 60.0, int64_t(i / 60.0 * 250) * 4'000'000, 4'000'000);
    for (int i = 0; i < 12; ++i) t = clock.Next(1 / 60.0, 1'648'000'000, 4'000'000);
    Below("a pause: away from the last step (ns)", std::abs(double(t - 1'648'000'000)), 0);
    Below("begun again: away from its time (ns)", double(clock.Next(1 / 60.0, 8'000'000, 4'000'000)), 8e6);
  }
  {  // Turning goes the short way, and what is put elsewhere does not fly there.
    const rs_pose a{{0, 0, 0}, {std::cos(1.5), 0, 0, std::sin(1.5)}}, b{{0.1, 0, 0}, {-std::cos(1.6), 0, 0, -std::sin(1.6)}}, far{{50, 0, 0}, {1, 0, 0, 0}};
    const rs_pose half = robosim::Between(a, b, 0.5);
    Below("half a turn: angle (rad)", std::abs(std::abs(std::atan2(half.q[3], half.q[0])) - 1.55), 1e-9);
    Below("put elsewhere: on the way (m)", robosim::Between(a, far, 0.5).p[0], 0);
  }

  std::filesystem::remove_all(argv[3]);
  Falls("live", argv[1], argv[2], nullptr, 4'000'000);
  Falls("while it is recorded", argv[1], argv[2], argv[3], 4'000'000);
  Falls("from the recording", argv[3], argv[2], nullptr, 4'000'000);
  return failures != 0;
}

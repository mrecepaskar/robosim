// The wind: its strength, spectrum and profile, that two places feel it differently, recordings, gusts, and that all of it is
// set, asked for and saved through the C interface. A drone-like body with propellers is pushed by it.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "../src/wind_clock.hpp"
#include "robosim/core.h"

static int failures = 0;
static void Check(const char *what, bool ok, double value = 0) {
  std::printf("%s %s (%.4g)\n", ok ? "ok  " : "FAIL", what, value);
  failures += !ok;
}
static void Near(const char *what, double got, double want, double tolerance) {
  std::printf("%s %s: %.4g, wanted %.4g +- %.2g\n", std::fabs(got - want) <= tolerance ? "ok  " : "FAIL", what, got, want, tolerance);
  failures += !(std::fabs(got - want) <= tolerance);
}
using gz::math::Vector3d;

int main(int argc, char **argv) {
  if (argc < 4) return 2;
  using namespace robosim;
  {  // The fast sum of the waves is the plain one, also far away and long after the start.
    Waves waves;
    std::mt19937 random(5);
    const auto uniform = [&] { return random() / 4294967296.0; };
    for (int i = 0; i < Waves::kCount; ++i) {
      for (auto &k : waves.k) k[i] = 12 * uniform() - 6;
      waves.phase[i] = 2 * M_PI * uniform(), waves.size[i] = uniform();
    }
    double worst = 0;
    for (int n = 0; n < 1000; ++n) {
      const double x = 1e5 * (uniform() - 0.5), y = 1e4 * (uniform() - 0.5), z = 300 * uniform();
      double plain = 0;
      for (int i = 0; i < Waves::kCount; ++i) plain += waves.size[i] * std::cos(waves.k[0][i] * x + waves.k[1][i] * y + waves.k[2][i] * z + waves.phase[i]);
      worst = std::max(worst, std::fabs(plain - Sum(waves, x, y, z)));
    }
    Check("the waves are added up right", worst < 1e-7, worst);
  }
  {  // Statistics of a long time, 8 m/s from the west at 10 m.
    WindClock clock;
    rs_wind w = WindClock::Calm();
    w.speed = 8;
    clock.Set(w, "");
    const double dt = 0.05;
    const int n = 72000;  // an hour
    std::vector<double> u, v, z, near, far;
    for (int i = 0; i < n; ++i) {
      clock.Step(0, dt);
      const Vector3d a = clock.At({0, 0, 10});
      u.push_back(a.X()), v.push_back(a.Y()), z.push_back(a.Z());
      near.push_back(clock.At({0, 0.4, 10}).X()), far.push_back(clock.At({0, 200, 10}).X());
    }
    const auto mean = [](const std::vector<double> &x) { double s = 0; for (double a : x) s += a; return s / x.size(); };
    const auto cov = [&](const std::vector<double> &x, const std::vector<double> &y) {
      const double a = mean(x), b = mean(y);
      double s = 0;
      for (size_t i = 0; i < x.size(); ++i) s += (x[i] - a) * (y[i] - b);
      return s / x.size();
    };
    const double at6 = 8 * WindProfile(6.1, 10, 0.03), down = 0.1 * at6, flat = down / std::pow(0.177 + 0.000823 * 32.81, 0.4);
    Near("mean from the west, m/s", mean(u), 8, 0.35);
    Near("gusts along the wind, MIL-F-8785C, m/s", std::sqrt(cov(u, u)), flat, 0.12 * flat);
    Near("gusts across, m/s", std::sqrt(cov(v, v)), flat, 0.12 * flat);
    Near("gusts up and down, m/s", std::sqrt(cov(z, z)), down, 0.12 * down);
    Check("two propellers feel nearly the same", cov(u, near) / cov(u, u) > 0.95, cov(u, near) / cov(u, u));
    Check("200 m apart they do not", std::fabs(cov(u, far) / cov(u, u)) < 0.35, cov(u, far) / cov(u, u));
    // Kolmogorov: the difference over a time grows with its power 2/3 while eddies are small.
    const auto differs = [&](int lag) { double s = 0; for (int i = lag; i < n; ++i) s += std::pow(u[i] - u[i - lag], 2); return s / (n - lag); };
    const double slope = std::log(differs(40) / differs(8)) / std::log(5.0);
    Near("slope of the structure function", slope, 2.0 / 3, 0.12);
    Near("half as fast close to the ground", mean(u) * WindProfile(0.5, 10, 0.03) / 8, 0.49, 0.05);
    w.turbulence = 0;
    clock.Set(w, "");
    Near("without turbulence it is even", clock.At({3, 5, 10}).X(), 8, 1e-9);
    clock.Gust(6, 4);
    double most = 0;
    for (int i = 0; i < 100; ++i) clock.Step(0, dt), most = std::max(most, clock.At({0, 0, 10}).X());
    Near("one gust of 6 m/s at its height", most, 14, 0.02);
    Near("and after it", clock.At({0, 0, 10}).X(), 8, 1e-9);
  }
  const std::string table = std::string(argv[3]) + "/wind_test.csv";
  {
    std::ofstream(table) << "# measured\ntimestamp;wind_speed;wind_direction\n1000;2;180\n1010;6;180\n1020;4;90\n1030;4;90\n";
    const WindRecord r = WindRecord::Read(table, 0);
    Near("recording: its length", r.length, 40, 1e-9);
    Near("between two points", r.At(5).Y(), 4, 1e-9);
    Near("from the east it goes west", r.At(25).X(), -4, 1e-9);
    Near("again from the start", r.At(45).Y(), 4, 1e-9);
    Check("no jolt at the end", (r.At(39.999) - r.At(40.001)).Length() < 0.01, (r.At(39.999) - r.At(40.001)).Length());
    std::ofstream(table + "2") << "time,speed\n0,1\n0,2\n";
    std::string why;
    try { WindRecord::Read(table + "2", 0); } catch (const std::exception &e) { why = e.what(); }
    Check("a time that stands still is refused with its line", why.find("line 3") != std::string::npos);
  }
  char err[512] = "";
  rs_config config = {RS_ABI_VERSION, argv[1], argv[2], nullptr};
  rs_world *world = rs_open(&config, err, sizeof err);
  if (!world) return std::printf("FAIL %s\n", err), 1;
  rs_wind w;
  rs_get_wind(world, &w);
  Near("speed in the world file", w.speed, 5, 1e-9);
  const double here[3] = {0, 0, 10};
  double air[3];
  rs_wind_at(world, here, air);
  Near("from the south it goes north", air[1], 5, 1e-6);
  rs_id body = 0, wing = 0;
  rs_entity all[64];
  const size_t n = rs_entities(world, all, 64);
  for (size_t i = 0; i < n; ++i) if (all[i].kind == RS_MODEL && !std::strcmp(all[i].name, "tube")) body = all[i].id;
  for (size_t i = 0; i < n; ++i) if (all[i].kind == RS_MODEL && !std::strcmp(all[i].name, "wing")) wing = all[i].id;
  Check("the models are there", body != 0 && wing != 0);
  w.speed = 5, w.gust = 90;
  Check("a gust of 90 m/s is refused", rs_set_wind(world, &w, err, sizeof err) != 0 && std::strstr(err, "gust"));
  w.gust = 0, std::snprintf(w.record, sizeof w.record, "nothing_here");
  Check("a missing recording is refused", rs_set_wind(world, &w, err, sizeof err) != 0 && std::strstr(err, "nothing_here"));
  std::snprintf(w.record, sizeof w.record, "%s", table.c_str()), w.turbulence = 0;
  Check("a recording is taken", rs_set_wind(world, &w, err, sizeof err) == 0);
  while (rs_sim_time_ns(world) < 5'000'000'000) if (rs_step(world, 1)) return 1;
  rs_wind_at(world, here, air);
  Near("after 5 s it blows as recorded", air[1], 4, 0.02);
  // It climbs until its own way up takes the angle of 0.1 away: at a tenth of the wind.
  double way[3] = {}, turn[3];
  rs_velocity(world, wing, way, turn);
  Check("a wing of Gazebo's kind is lifted and pushed by it", way[2] > 0.3 && way[2] < 0.45 && way[1] > 0.01, way[2]);
  std::vector<float> speed(41), from(41);
  double span = 0, now = 0;
  rs_wind_graph(world, 40, speed.data(), from.data(), &span, &now);
  Near("curve: length", span, 40, 1e-9), Near("curve: present", now, 5, 0.02), Near("curve: value at 10 s", speed[10], 6, 1e-3), Near("curve: from", from[5], 180, 1e-3);
  rs_environment e;
  rs_get_environment(world, &e);
  Near("drift for rain, m", e.wind_drift[1], 2 * 5 + 0.4 * 25 / 2, 0.1);
  const std::string saved = std::string(argv[3]) + "/wind_saved.sdf";
  Check("save", rs_save(world, saved.c_str(), err, sizeof err) == 0);
  rs_close(world);
  config.world_file = saved.c_str();
  world = rs_open(&config, err, sizeof err);
  if (!world) return std::printf("FAIL %s\n", err), 1;
  rs_get_wind(world, &w);
  Check("the saved world has the recording", !std::strcmp(w.record, table.c_str()) && w.turbulence == 0);
  rs_close(world);
  std::printf("%s, %d failures\n", failures ? "FAIL" : "PASS", failures);
  return failures != 0;
}

// Drops on the glass of a camera: how many the rain brings, where none come, and that they dry.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <gz/msgs/image.pb.h>
#include <gz/transport/Node.hh>

#include "../src/drops.hpp"
#include "robosim/core.h"

#define CHECK(ok) \
  do { if (!(ok)) { std::fprintf(stderr, "FAIL line %d: %s (%s)\n", __LINE__, #ok, err); std::exit(1); } } while (0)

int main(int argc, char **argv) {
  char err[512] = "";
  CHECK(argc == 3);
  // 3.6 mm an hour are a millilitre a second on a square metre: 566 drops of 1.5 mm.
  // Marshall and Palmer's drops above 0.5 mm: 533 in a cubic metre, and 1730 a second on a square metre of ground.
  const auto hits = [](std::array<double, 3> way, std::array<double, 3> speed) { robosim::Wetting w; robosim::RainHits(3.6, way, speed, w); return w.hits; };
  CHECK(std::fabs(hits({0, 0, 1}, {0, 0, 0}) - 1730) < 90);
  CHECK(std::fabs(hits({1, 0, 0}, {11, 0, 0}) - 11 * 533) < 180);
  CHECK(hits({0, 0, -1}, {0, 0, 0}) < 200);

  // The glass alone, before a bright sky over dark ground.
  {
    using Image = std::vector<uint8_t>;
    constexpr int kW = 480, kH = 360;
    Image scene(kW * kH * 3);
    for (size_t i = 0; i < scene.size(); ++i) scene[i] = i < scene.size() / 2 ? 200 : 30;
    const auto seen = [&](robosim::LensDrops &lens) { Image p = scene; lens.Paint(p.data(), kW, kH); return p; };
    const auto at = [](const Image &p, int x, int y) { return int(p[3 * (y * kW + x) + 1]); };
    const auto changed = [&](const Image &p, int x0, int x1) {
      int n = 0;
      for (int y = 0; y < kH; ++y)
        for (int x = x0; x < x1; ++x) n += std::abs(at(p, x, y) - at(scene, x, y)) > 4;
      return double(n) / ((x1 - x0) * kH);
    };
    int64_t t = 0;
    const auto pass = [&](robosim::LensDrops &lens, const robosim::Wetting &wet, double seconds) { for (int i = 0; i < seconds * 20; ++i) lens.Step(t += 50'000'000, wet); };
    robosim::LensDrops lens(28, 4);
    lens.Look(0.7, 1.7);
    CHECK(seen(lens) == scene);
    robosim::Wetting wet;
    robosim::RainHits(8, {1, 0, 0}, {5, 0, 0}, wet);
    wet.cold = -10, wet.air = {0, 0, -5};
    pass(lens, wet, 15);
    const Image water = seen(lens);
    // The world stands on its head in a drop: it is dark before the sky and bright before the ground. It has no sharp edge.
    double sky = 0, ground = 0, steepest = 0;
    for (int y = 1; y < kH; ++y)
      for (int x = 1; x < kW; ++x) {
        (y < kH / 2 ? sky : ground) += at(water, x, y) - at(scene, x, y);
        if (std::abs(y - kH / 2) > 1) steepest = std::max({steepest, std::fabs(double(at(water, x, y) - at(water, x - 1, y))), std::fabs(double(at(water, x, y) - at(water, x, y - 1)))});
      }
    std::printf("drops: %zu, before the sky %.1f, before the ground %.1f, at most %.0f from pixel to pixel\n", lens.Count(), sky / (kW * kH / 2), ground / (kW * kH / 2), steepest);
    CHECK(lens.Count() > 20 && sky < -kW * kH / 2 && ground > kW * kH / 2 && steepest < 24);
    // They hang there for minutes, and dry.
    wet.hits = 0;
    const size_t hung = lens.Count();
    pass(lens, wet, 60);
    CHECK(lens.Count() > hung / 5 && lens.Count() < hung);
    pass(lens, wet, 3600);
    CHECK(lens.Count() == 0 && seen(lens) == scene);

    // The wind of a fast flight drives them to the sides, and leaves those in the middle, where it stands still.
    robosim::RainHits(8, {1, 0, 0}, {31, 0, 0}, wet);
    wet.air = {0, 0, -31};
    pass(lens, wet, 8);
    wet.hits = 0;
    pass(lens, wet, 3);
    const Image blown = seen(lens);
    std::printf("in the wind: %.2f of the middle, %.2f of the sides\n", changed(blown, 160, 320), (changed(blown, 0, 80) + changed(blown, 400, 480)) / 2);
    CHECK(changed(blown, 160, 320) > 1.5 * (changed(blown, 0, 80) + changed(blown, 400, 480)) / 2);

    // Freezing rain stays where it froze, and more ice comes on top. It thaws again.
    wet = {};
    robosim::RainHits(8, {1, 0, 0}, {31, 0, 0}, wet);
    wet.air = {0, 0, -31}, wet.cold = 8;
    robosim::LensDrops frozen(28, 4);
    frozen.Look(0.7, 1.7);
    double ice = 0;
    for (int k = 0; k < 3; ++k) {
      pass(frozen, wet, 50);
      std::printf("freezing rain, %d s: %.2f mm of ice\n", 50 * (k + 1), frozen.Ice());
      CHECK(frozen.Ice() > ice + 0.05);
      ice = frozen.Ice();
    }
    wet.hits = 0;
    pass(frozen, wet, 120);
    const Image stays = seen(frozen);
    pass(frozen, wet, 300);
    CHECK(frozen.Count() == 0 && seen(frozen) == stays && changed(stays, 0, kW) > 0.6);
    wet.cold = -10;
    pass(frozen, wet, 400);
    CHECK(frozen.Ice() == 0 && frozen.Count() == 0 && seen(frozen) == scene);

    // A cloud with 0.35 g of droplets in a cubic metre: 0.3 of them freeze to the glass, 195 g to a square metre in a minute.
    wet.cold = 8, wet.cloud = 0.35;
    robosim::LensDrops rime(28, 4);
    rime.Look(0.7, 1.7);
    pass(rime, wet, 60);
    std::printf("a minute in a cloud: %.2f mm of ice\n", rime.Ice());
    CHECK(rime.Ice() > 0.2 && rime.Ice() < 0.45);
  }

  const rs_config c{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  rs_world *w = rs_open(&c, err, sizeof err);
  CHECK(w);
  std::mutex mutex;
  std::map<std::string, std::string> images;
  std::map<std::string, int> count;
  gz::transport::Node node;
  for (const std::string name : {"open", "under", "up", "bare"})
    CHECK(node.Subscribe<gz::msgs::Image>("/" + name, [&, name](const gz::msgs::Image &m) {
      std::lock_guard lock(mutex);
      images[name] = m.data(), ++count[name];
    }));
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  std::vector<rs_camera> cameras(rs_cameras(w, nullptr, 0));
  CHECK(cameras.size() == 4 && rs_cameras(w, cameras.data(), 4) == 4);
  std::vector<uint8_t> scene(640 * 480 * 3);  // bright above, dark below
  for (size_t i = 0; i < scene.size(); ++i) scene[i] = i < scene.size() / 2 ? 220 : 40;

  double all = 0;
  int made = 0;
  const auto run = [&](int pictures) {
    for (int n = 0; n < pictures; ++n) {
      CHECK(!rs_step(w, 10));
      for (const auto &one : cameras) {
        const auto start = std::chrono::steady_clock::now();
        CHECK(!rs_publish_image(w, one.id, RS_IMAGE_RGB8, rs_sim_time_ns(w), scene.data(), scene.size(), err, sizeof err));
        all += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count(), ++made;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    std::map<std::string, double> changed;
    std::lock_guard lock(mutex);
    for (const auto &[name, data] : images) {
      CHECK(data.size() == scene.size());
      size_t other = 0;
      for (size_t i = 0; i < data.size(); i += 3) other += std::abs(static_cast<uint8_t>(data[i]) - scene[i]) > 3;
      changed[name] = 100.0 * other / (640 * 480);
      std::printf("  %-6s %.1f %% changed\n", name.c_str(), changed[name]);
    }
    return changed;
  };
  std::puts("40 s in rain:");
  auto now = run(400);
  CHECK(now["open"] > 0.5 && now["up"] > 2 * now["open"] && now["up"] < 90 && now["under"] == 0 && now["bare"] == 0);
  const rs_weather dry{};
  CHECK(!rs_set_weather(w, &dry, err, sizeof err));
  std::puts("30 s later without:");
  const double before = now["open"];
  now = run(300);
  CHECK(now["open"] < before && now["under"] == 0);
  // As a hand that wipes it: another glass.
  char told[2048];
  for (const char *words : {"camera=open glass=20", "camera=up glass=0"}) CHECK(!rs_tell(w, "camera", words, told, sizeof told));
  now = run(2);
  CHECK(now["open"] == 0 && now["up"] == 0 && std::strstr(told, " glass=0 "));
  std::printf("%.1f ms a picture\n", all / made);
  rs_close(w);
  std::puts("drops: ok");
}

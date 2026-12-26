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

  // Frost: what hangs on the glass stays, turns white and runs no more; when it thaws it dries.
  {
    robosim::LensDrops lens(30, 4);
    robosim::Wetting wet;
    wet.hits = 4000, wet.slope = 2.5, wet.cold = -10;
    int64_t t = 0;
    const auto pass = [&](double seconds) { for (int i = 0; i < seconds * 10; ++i) lens.Step(t += 100'000'000, wet); };
    pass(10);
    wet.hits = 0, wet.cold = 20;
    const size_t there = lens.Count();
    const auto picture = [&] {
      std::vector<uint8_t> image(320 * 240 * 3);
      for (size_t i = 0; i < image.size(); ++i) image[i] = i < image.size() / 2 ? 200 : 30;
      lens.Paint(image.data(), 320, 240);
      return image;
    };
    const auto water = picture();
    pass(90);
    const auto frozen = picture();
    CHECK(there > 5 && lens.Count() >= there * 9 / 10);
    pass(300);
    CHECK(lens.Count() >= there * 9 / 10 && picture() == frozen);
    // A drop of water shows the bright sky below, and the dark ground above; ice is as bright everywhere.
    double upper[2] = {}, n = 0;
    for (size_t i = 0; i < 320 * 100 * 3; ++i)
      if (std::abs(water[i] - 200) > 40) upper[0] += water[i], upper[1] += frozen[i], ++n;
    std::printf("drops before the bright half: water %.0f, ice %.0f\n", upper[0] / n, upper[1] / n);
    CHECK(n > 30 && upper[1] / n > upper[0] / n + 25);
    wet.cold = -10;
    pass(200);
    CHECK(lens.Count() == 0);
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
  std::puts("100 s later without:");
  now = run(1000);
  CHECK(now["open"] < 0.5 && now["up"] < 3);
  std::printf("%.1f ms a picture\n", all / made);
  rs_close(w);
  std::puts("drops: ok");
}

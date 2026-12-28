// Trees through the year: the file beside a leaf image, the words that set the season, and beams that pass where leaves have fallen.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>

#include <gz/msgs/laserscan.pb.h>
#include <gz/transport/Node.hh>

#include "robosim/core.h"

#define CHECK(ok) \
  do { if (!(ok)) { std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #ok); std::exit(1); } } while (0)

int main(int argc, char **argv) {
  CHECK(argc == 4);
  rs_season year{};
  CHECK(rs_image_season(argv[3], &year) == 1);
  CHECK(std::strstr(year.picture, "/tests/season/leaf_season.png") && !*year.bloom);
  CHECK(year.out[0] == 4 && year.out[1] == 5 && year.fall[0] == 10 && year.fall[1] == 11 && std::fabs(year.autumn[2][0] - 0.2) < 1e-6);
  CHECK(!rs_image_season("there_is_none.png", &year) && !rs_image_season(nullptr, &year));

  char err[512] = "", told[4096] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  rs_world *w = rs_open(&config, err, sizeof err);
  if (!w) std::fprintf(stderr, "%s\n", err);
  CHECK(w);
  gz::transport::Node node;
  std::mutex mutex;
  gz::msgs::LaserScan scan;
  node.Subscribe<gz::msgs::LaserScan>("/scan", [&](const auto &m) { std::lock_guard l(mutex); scan = m; });
  std::this_thread::sleep_for(std::chrono::milliseconds(700));
  // Which of the four quarters of the plate stop the beam: leaves that open and fall first, in the middle, last, and a twig.
  const auto seen = [&] {
    for (int i = 0; i < 160; ++i) CHECK(!rs_step(w, 1));
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    std::lock_guard l(mutex);
    CHECK(scan.ranges_size() == 61);
    std::string out;
    for (const double y : {1.5, 0.5, -0.5, -1.5}) {
      const double most = std::atan2(1.5, 4), a = std::atan2(y, 4);
      const int i = static_cast<int>(std::lround((a + most) / (2 * most) * 60));
      const double depth = scan.ranges(i) * std::cos(-most + 2 * most * i / 60);
      CHECK(std::fabs(depth - 4) < 1e-3 || std::fabs(depth - 8) < 1e-3);
      out += depth < 5 ? 'x' : '.';
    }
    return out;
  };
  const auto tell = [&](const char *words) { return rs_tell(w, "weather", words, told, sizeof told) == 0; };
  const auto expect = [&](const char *words, const char *want) {
    CHECK(tell(words));
    const std::string got = seen();
    std::printf("%s: %s, wanted %s\n", words, got.c_str(), want);
    CHECK(got == want);
  };
  CHECK(seen() == "...x");  // the world file says winter
  expect("season=summer", "xxxx");
  expect("season=4.5", "xx.x");
  expect("season=10.5", "..xx");
  expect("sky=overcast", "..xx");  // another sky, the same time of the year
  expect("season=12.5", "...x");
  expect("season=2", "...x");
  expect("season=0", "xxxx");  // not said: summer
  rs_environment e;
  CHECK(tell("season=autumn") && !rs_step(w, 1));
  rs_get_environment(w, &e);
  CHECK(std::fabs(e.weather.season - 10.7) < 1e-9);
  for (const char *wrong : {"season=13", "season=0.5", "season=-2", "season=monsoon"}) CHECK(!tell(wrong));
  rs_close(w);
  std::puts("ok");
}

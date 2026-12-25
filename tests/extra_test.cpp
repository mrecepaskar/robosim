// Event camera, motion camera, sonars and labels in point clouds against what geometry says.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <gz/msgs/image.pb.h>
#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/pointcloud_packed.pb.h>
#include <gz/transport/Node.hh>

#include "robosim/core.h"

static int failures;
static void Near(const char *what, double got, double want, double tolerance) {
  const bool ok = std::fabs(got - want) <= tolerance || got == want;
  std::printf("%s %s: %.4f, expected %.4f\n", ok ? "ok  " : "FAIL", what, got, want);
  failures += !ok;
}

struct Event {
  uint16_t x, y;
  uint32_t t;
  int8_t polarity, rest[3];
};

int main(int argc, char **argv) {
  if (argc != 4) return 2;
  char err[512] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  rs_world *w = rs_open(&config, err, sizeof err);
  if (!w) return std::printf("open failed: %s\n", err), 1;
  std::mutex mutex;
  std::map<std::string, std::vector<gz::msgs::PointCloudPacked>> clouds;
  std::map<std::string, std::vector<gz::msgs::Image>> images;
  std::map<std::string, std::vector<double>> ranges;
  gz::transport::Node node;
  for (const std::string topic : {"/events", "/noisy", "/lidar/points"}) {
    std::function<void(const gz::msgs::PointCloudPacked &)> take = [&, topic](const gz::msgs::PointCloudPacked &m) { std::lock_guard lock(mutex); clouds[topic].push_back(m); };
    node.Subscribe(topic, take);
  }
  for (const std::string topic : {"/events/image", "/flow", "/flow/colored", "/driving", "/driving/colored", "/sonar/picture"}) {
    std::function<void(const gz::msgs::Image &)> take = [&, topic](const gz::msgs::Image &m) { std::lock_guard lock(mutex); images[topic].push_back(m); };
    node.Subscribe(topic, take);
  }
  for (const std::string topic : {"/sonar/wall", "/sonar/askew", "/sonar/near", "/sonar/far"}) {
    std::function<void(const gz::msgs::LaserScan &)> take = [&, topic](const gz::msgs::LaserScan &m) { std::lock_guard lock(mutex); ranges[topic].push_back(m.ranges(0)); };
    node.Subscribe(topic, take);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(700));
  char told[4000] = "";
  for (int i = 0; i < 1500; ++i) rs_step(w, 1);
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  rs_tell(w, "camera", "camera=eyes/events", told, sizeof told);
  std::printf("%s\n", told);
  Near("it says what it is", std::strstr(told, "kind=events") && std::strstr(told, "threshold=0.2") ? 1 : 0, 1, 0);
  Near("a wrong setting is refused", rs_tell(w, "camera", "camera=eyes/events colour=2", told, sizeof told) != 0, 1, 0);

  std::lock_guard lock(mutex);
  const double focal = 100 / std::tan(0.5);
  {  // events
    std::vector<std::pair<double, Event>> all;
    for (const auto &m : clouds["/events"]) {
      const double base = m.header().stamp().sec() + 1e-9 * m.header().stamp().nsec();
      std::vector<Event> some(m.width());
      std::memcpy(some.data(), m.data().data(), m.data().size());
      for (const Event &e : some) all.push_back({base + 1e-9 * e.t, e});
    }
    Near("messages of events, 250 a second", static_cast<double>(clouds["/events"].size()), 750, 15);
    // The edge starts at y = -2 and its front lies at x = 9.9: it passes column 100 after 2 s, column 100 - k later.
    // White comes from the right, where the light then rises by ln(0.614 / 0.020), as sRGB 0.8 and 0.1 are 0.604 and 0.010.
    int wrong = 0;
    double worst = 0;
    std::map<int, int> in_row;
    for (const auto &[time, e] : all) {
      if (e.polarity != 1) ++wrong;
      const double edge = -2 + time, column = 100 - focal * edge / 9.9;
      if (e.y == 50) ++in_row[e.x];
      worst = std::max(worst, std::fabs(column - e.x - 0.5));
    }
    Near("events that darken", wrong, 0, 0);
    Near("the farthest event from the edge, pixels", worst, 0, 1.2);
    int least = 1000, most = 0;
    for (int x = 90; x < 130; ++x) least = std::min(least, in_row[x]), most = std::max(most, in_row[x]);
    Near("events for each pixel, the same everywhere", least, most, 1);
    Near("as many as the light rises in thresholds", most, std::log(0.614 / 0.020) / 0.2, 1.5);
    Near("all in the rows the edge covers", static_cast<double>(all.size()) / (100.0 * static_cast<double>(most)), focal * 3 / 9.9, 6);
  }
  {
    double count = 0;
    for (const auto &m : clouds["/noisy"]) count += m.width();
    Near("noise without a cause: events a second and pixel", count / 3 / 20000, 2, 0.1);
  }
  {  // the wall moves 0.1 m between two pictures
    const auto &m = images["/flow"].back();
    std::vector<float> f(m.data().size() / 4);
    std::memcpy(f.data(), m.data().data(), m.data().size());
    const float *p = &f[3 * (50 * 200 + 60)];
    Near("motion of a wall to the left, pixels", p[0], -focal * 0.1 / 9.9, 0.002);
    Near("  and down", p[1], 0, 0.002);
    Near("  distance", p[2], 9.9, 0.001);
  }
  {  // 5 m/s ahead and 0.2 rad/s to the left; the velocity counts in the world or the body, so take it from the poses
    const auto &m = images["/driving"].back();
    std::vector<float> f(m.data().size() / 4);
    std::memcpy(f.data(), m.data().data(), m.data().size());
    const float *sky = &f[3 * (10 * 200 + 99)];
    Near("the sky, when the camera turns by 0.02 rad", sky[0], focal * 0.02, 0.05);
    Near("  distance", std::isinf(sky[2]), 1, 0);
    // A point of the floor 0.999 m below the eye: 0.5 m further away in the picture before.
    const float *floor = &f[3 * (90 * 200 + 99)];
    const double far = 0.999 * focal / 40.5;
    Near("the floor, distance", floor[2], far, 0.01);
    Near("  pixels down", floor[1], 40.5 - focal * 0.999 / (far + 0.5), 0.15);
  }
  Near("sonar: a wall at 4 m", ranges["/sonar/wall"].back(), 4, 0.02);
  Near("sonar: a wall askew is not heard", std::isinf(ranges["/sonar/askew"].back()), 1, 0);
  Near("sonar: a thin pole near", ranges["/sonar/near"].back(), 0.98, 0.02);
  Near("sonar: a thin pole far is not heard", std::isinf(ranges["/sonar/far"].back()), 1, 0);
  {
    const auto &m = images["/sonar/picture"].back();
    Near("sonar picture, columns", m.width(), 512, 0);
    // A ball 20 degrees to the left, 10 m away; the bottom behind it lies in its shadow.
    const auto at = [&](double range, double degrees) {
      const double column = (2.2689 / 2 - degrees * M_PI / 180) / 2.2689 * 512, row = 511 - (range - 0.5) / 29.5 * 512;
      double sum = 0;
      for (int dy = -2; dy <= 2; ++dy)
        for (int dx = -2; dx <= 2; ++dx) sum += static_cast<uint8_t>(m.data()[static_cast<size_t>(std::lround(row) + dy) * 512 + static_cast<size_t>(std::lround(column) + dx)]);
      return sum / 25;
    };
    const double ball = at(9.75, 20), shadow = at(13.5, 20), beside = at(13.5, 32), water = at(5, 20);
    std::printf("sonar picture: ball %.0f, bottom behind it %.0f, beside %.0f, water before it %.0f\n", ball, shadow, beside, water);
    Near("the ball stands out", ball > 1.5 * beside, 1, 0);
    Near("it throws a shadow", shadow < 0.5 * beside, 1, 0);
  }
  {
    const auto &m = clouds["/lidar/points"].back();
    int label = 0, all = 0;
    for (uint32_t i = 0; i < m.width(); ++i) {
      uint32_t instance;
      std::memcpy(&instance, &m.data()[i * m.point_step() + 12], 4);
      ++all, label += m.data()[i * m.point_step() + 22] == 7 && instance > 0;
    }
    Near("fields of a labelled cloud", m.field_size(), 7, 0);
    Near("points that know their label", label, all, 0);
  }
  for (const auto &[topic, all] : images) {
    const auto &m = all[all.size() / 2 + (topic == "/events/image" ? all.size() / 4 : 0)];
    if (m.pixel_format_type() == gz::msgs::PixelFormatType::RGB_FLOAT32) continue;
    std::string name = topic.substr(1);
    std::replace(name.begin(), name.end(), '/', '_');
    std::ofstream(std::string(argv[3]) + "/" + name + ".pnm", std::ios::binary) << (m.pixel_format_type() == gz::msgs::PixelFormatType::L_INT8 ? "P5 " : "P6 ") << m.width() << ' ' << m.height() << " 255\n" << m.data();
  }
  rs_close(w);
  std::printf("%d failures\n", failures);
  return failures > 0;
}

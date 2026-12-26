// The lens and the sensor of a camera: each setting is checked by what it does to a known picture.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <gz/msgs/camera_info.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/transport/Node.hh>

#include "robosim/core.h"

#define CHECK(ok) \
  do { if (!(ok)) { std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #ok); std::_Exit(1); } } while (0)

constexpr int kWide = 400, kHigh = 300;
using Image = std::vector<uint8_t>;

int main(int argc, char **argv) {
  CHECK(argc == 4);
  std::filesystem::create_directories(argv[3]);
  char err[512] = "", told[4096];
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  rs_world *w = rs_open(&config, err, sizeof err);
  if (!w) std::fprintf(stderr, "%s\n", err);
  CHECK(w);
  rs_camera cam;
  CHECK(rs_cameras(w, &cam, 1) == 1);
  const auto tell = [&](const std::string &words) {
    const int bad = rs_tell(w, "camera", words.c_str(), told, sizeof told);
    return std::string(bad ? "error: " : "") + told;
  };
  gz::transport::Node node;
  std::mutex mutex;
  Image got;
  gz::msgs::CameraInfo info;
  std::string base(cam.topic);
  base = base.substr(0, base.rfind('/'));
  node.Subscribe<gz::msgs::Image>(cam.topic, [&](const auto &m) { std::lock_guard l(mutex); got.assign(m.data().begin(), m.data().end()); });
  node.Subscribe<gz::msgs::CameraInfo>(base + "/camera_info", [&](const auto &m) { std::lock_guard l(mutex); info = m; });
  for (int i = 0; i < 100 && !rs_camera_wanted(w, cam.id); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(30));
  const auto shoot = [&](const std::function<double(int, int, int)> &scene) {
    CHECK(rs_get_camera(w, cam.id, &cam) == 0);
    Image in(size_t{3} * cam.width * cam.height);
    for (uint32_t i = 0; i < in.size(); ++i) in[i] = static_cast<uint8_t>(std::lround(scene(i / 3 % cam.width, i / 3 / cam.width, i % 3)));
    {
      std::lock_guard l(mutex);
      got.clear();
    }
    CHECK(rs_publish_image(w, cam.id, RS_IMAGE_RGB8, rs_sim_time_ns(w), in.data(), in.size(), err, sizeof err) == 0);
    for (int i = 0; i < 200; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      std::lock_guard l(mutex);
      if (!got.empty()) return got;
    }
    CHECK(!"a picture came");
    return got;
  };
  const auto at = [](const Image &p, int x, int y, int k = 1) { return double(p[3 * (size_t(y) * kWide + x) + k]); };
  const auto grey = [](int, int, int) { return 120.0; };
  const auto keep = [&](const char *name, const Image &p) {
    std::FILE *f = std::fopen((std::string(argv[3]) + "/" + name + ".ppm").c_str(), "wb");
    std::fprintf(f, "P6 %d %d 255\n", kWide, kHigh), std::fwrite(p.data(), 1, p.size(), f), std::fclose(f);
  };

  // What the model says.
  CHECK(tell("") == "cameras=\"head/eye\"");
  CHECK(tell("camera=eye").find("camera=head/eye size=400x300 rate=20 topic=/") == 0 && tell("camera=eye").find(" fov=60 focal=5.34") != std::string::npos);
  const std::string usual = tell("camera=eye");
  CHECK(cam.f_number == 2.8 && cam.focus == 5 && !cam.manual_exposure && cam.side_count == 0);
  Image p = shoot(grey);
  CHECK(at(p, 200, 150) == 120 && std::fabs(at(p, 0, 0) - 60) <= 2 && at(p, 0, 150) < 105 && at(p, 0, 150) > 80);

  // The angle, live.
  const uint32_t before = cam.version;
  CHECK(tell("camera=ad/ey").find("camera=head/eye ") == 0);  // a part that only one has
  CHECK(tell("camera=eye vignetting=0 fov=30").find("fov=30") != std::string::npos);
  CHECK(rs_get_camera(w, cam.id, &cam) == 0 && std::fabs(cam.horizontal_fov - M_PI / 6) < 1e-9 && cam.version != before);
  p = shoot(grey);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  {
    std::lock_guard l(mutex);
    CHECK(std::fabs(info.intrinsics().k(0) - 200 / std::tan(M_PI / 12)) < 1e-6);
  }
  CHECK(tell("camera=eye zoom=2").find("fov=32.2") != std::string::npos);         // half of the tangent
  CHECK(tell("camera=eye sensor=36 focal=50").find("fov=39.59") != std::string::npos);  // as in every table of lenses
  CHECK(tell("camera=eye fov=60 k1=-0.2 k2=0.03").find("k1=-0.2 k2=0.03") != std::string::npos);
  CHECK(rs_get_camera(w, cam.id, &cam) == 0 && cam.width > kWide);  // a barrel sees more than the flat picture
  // A straight upright line at the side bends: x = f (u (1 + k1 r2 + k2 r4)) + c, with u = 0.4.
  const double drawn = cam.width / (2 * std::tan(cam.horizontal_fov / 2)), line = cam.width / 2.0 + 0.4 * drawn;
  p = shoot([&](int x, int, int) { return std::fabs(x + 0.5 - line) < 3 ? 250.0 : 10.0; });
  const auto find = [&](int y) {
    double sum = 0, mass = 0;
    for (int x = 210; x < kWide; ++x) sum += (x + 0.5) * (at(p, x, y) - 10), mass += at(p, x, y) - 10;
    return sum / mass;
  };
  for (const double v : {0.0, 0.3}) {
    const double r = 0.16 + v * v, f = 1 - 0.2 * r + 0.03 * r * r, focal = 200 / std::tan(M_PI / 6);
    std::printf("line at %.2f, expected %.2f\n", find(static_cast<int>(150 + focal * v * f)), 200 + focal * 0.4 * f);
    CHECK(std::fabs(find(static_cast<int>(150 + focal * v * f)) - (200 + focal * 0.4 * f)) < 0.7);
  }
  CHECK(tell("camera=eye k1=0 k2=0").find("error") != 0);

  // A soft lens: the slope of an edge.
  const auto edge = [](int x, int, int) { return x < 200 ? 50.0 : 200.0; };
  tell("camera=eye blur=3");
  p = shoot(edge);
  CHECK(std::fabs(at(p, 199, 100) + at(p, 200, 100) - 250) <= 2);
  CHECK(std::fabs((at(p, 203, 100) - 50) / 150 - 0.5 * (1 + std::erf(3.5 / 3 / std::sqrt(2.0)))) < 0.02);
  // Colour fringes: red and blue part at the side, not in the middle.
  tell("camera=eye blur=0 aberration=8");
  p = shoot([](int x, int, int) { return x == 380 || x == 199 ? 250.0 : 0.0; });
  const auto centre = [&](int from, int to, int k) {
    double sum = 0, mass = 0;
    for (int x = from; x < to; ++x) sum += x * at(p, x, 150, k), mass += at(p, x, 150, k);
    return sum / mass;
  };
  std::printf("red %.2f, green %.2f, blue %.2f\n", centre(300, 400, 0), centre(300, 400, 1), centre(300, 400, 2));
  CHECK(std::fabs(centre(300, 400, 0) - centre(300, 400, 2) - 8 * 180.5 / 250) < 0.5 && std::fabs(centre(150, 250, 0) - centre(150, 250, 2)) < 0.2);

  // Rows one after the other, while the camera turns left at 2 rad/s: an upright line leans.
  tell("camera=eye aberration=0 rolling=0.02");
  CHECK(rs_step(w, 200) == 0);
  p = shoot([](int x, int, int) { return x >= 198 && x < 202 ? 250.0 : 0.0; });
  const double focal = 200 / std::tan(M_PI / 6);
  const auto middle = [&](int y) {
    double sum = 0, mass = 0;
    for (int x = 100; x < 300; ++x) sum += x * at(p, x, y), mass += at(p, x, y);
    return sum / mass;
  };
  std::printf("the line leans by %.2f pixels, expected %.2f\n", middle(299) - middle(0), focal * 2 * 0.02 * 299 / 300);
  CHECK(std::fabs(middle(299) - middle(0) - focal * 2 * 0.02 * 299 / 300) < 0.6);  // what is ahead moves to the right

  // Noise grows with ISO, about with its root in the light.
  const auto spread = [&](double value) {
    p = shoot([&](int, int, int) { return value; });
    double sum = 0, square = 0;
    for (const uint8_t v : p) sum += v, square += double(v) * v;
    sum /= double(p.size()), square /= double(p.size());
    CHECK(std::fabs(sum - value) < 1);
    return std::sqrt(square - sum * sum);
  };
  tell("camera=eye rolling=0 iso=100");
  CHECK(spread(180) < 0.01);
  tell("camera=eye iso=400");
  const double at400 = spread(180);
  tell("camera=eye iso=6400");
  const double at6400 = spread(180);
  std::printf("noise at ISO 400 and 6400: %.2f and %.2f\n", at400, at6400);
  CHECK(at400 > 1 && std::fabs(at6400 / at400 - 4) < 0.5);

  // Faults. All leave the most of the picture alone; mist takes the contrast.
  const auto changed = [&](const char *words, const char *name) {
    tell("camera=eye iso=100 dirt=0 scratches=0 crack=0 mist=0 ice=0 dead=0");
    const auto scene = [](int x, int y, int k) { return ((x / 25 + y / 25) % 2 ? 190.0 : 60.0) + 12 * k; };
    const Image clean = shoot(scene);
    CHECK(tell(std::string("camera=eye ") + words).find("error") != 0);
    p = shoot(scene);
    keep(name, p);
    CHECK(p == shoot(scene));  // the same fault stays where it is
    int n = 0;
    for (size_t i = 1; i < p.size(); i += 3) n += std::abs(p[i] - clean[i]) > 6;
    return double(n) / (kWide * kHigh);
  };
  const double dirt = changed("dirt=0.5", "dirt"), scratches = changed("scratches=0.6", "scratches"), crack = changed("crack=0.7", "crack"), dead = changed("dead=0.01", "dead");
  std::printf("changed: dirt %.3f, scratches %.3f, crack %.3f, dead %.4f\n", dirt, scratches, crack, dead);
  CHECK(dirt > 0.02 && dirt < 0.6 && scratches > 0.003 && scratches < 0.3 && crack > 0.01 && crack < 0.4 && dead > 0.008 && dead < 0.011);
  changed("mist=0.8", "mist");
  CHECK(at(p, 210, 160) > 60 && std::fabs(at(p, 187, 162) - at(p, 212, 162)) < 0.3 * 130);

  // Ice grows from the rim inwards, and what is frozen stays so.
  double iced = 0;
  Image less;
  for (const char *much : {"0.2", "0.45", "0.7", "1"}) {
    const double now = changed((std::string("ice=") + much).c_str(), (std::string("ice_") + much).c_str());
    std::printf("ice %s covers %.2f\n", much, now);
    CHECK(now > iced + (iced > 0 ? 0.08 : 0.02));
    iced = now;
    if (much[2] == '2') {
      int rim = 0, middle_ = 0;
      const Image iced_scene = shoot(grey);
      tell("camera=eye ice=0");
      const Image bare = shoot(grey);
      for (int y = 0; y < kHigh; ++y)
        for (int x = 0; x < kWide; ++x) {
          const bool other = std::fabs(at(iced_scene, x, y) - at(bare, x, y)) > 2;
          if (std::hypot(x - 200, y - 150) < 80) middle_ += other;
          if (std::hypot(x - 200, y - 150) > 200) rim += other;
        }
      std::printf("ice at the rim %d pixels, in the middle %d\n", rim, middle_);
      CHECK(rim > 500 && middle_ == 0);
    }
  }
  CHECK(iced > 0.8);
  tell("camera=eye ice=0");

  // For the host.
  CHECK(tell("camera=eye exposure=manual shutter=1/125 f_number=16 iso=100").find("exposure=manual") != std::string::npos);
  CHECK(rs_get_camera(w, cam.id, &cam) == 0 && cam.manual_exposure && std::fabs(cam.stops + 12) < 0.05);  // the sunny 16 rule
  tell("camera=eye iso=200");
  CHECK(rs_get_camera(w, cam.id, &cam) == 0 && std::fabs(cam.stops + 11) < 0.05);

  // As the model says, whatever was done.
  tell("camera=eye fov=30 k1=0.1 dirt=0.5 vignetting=1");
  CHECK(tell("camera=eye reset") == usual && tell("camera=eye dirt=0.3 reset").find("dirt=0.3") != std::string::npos);
  tell("camera=eye reset");

  CHECK(tell("camera=eye fov=200").find("error") == 0 && tell("camera=eye dirt=2").find("dirt goes from 0 to 1") != std::string::npos);
  CHECK(tell("camera=eye colour=3").find("no setting colour") != std::string::npos && tell("camera=nose fov=3").find("there are: head/eye") != std::string::npos);
  rs_close(w);
  std::puts("optics: ok");
}

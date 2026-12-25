// The cameras for NIR, SWIR, MWIR and LWIR against what physics says about plates in the sun, in the shade, at night and in fog.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <mutex>
#include <string>
#include <thread>

#include <gz/msgs/image.pb.h>
#include <gz/transport/Node.hh>

#include "../src/infrared.hpp"
#include "robosim/core.h"

#define CHECK(ok) \
  do { if (!(ok)) { std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #ok); std::exit(1); } } while (0)

namespace {
using namespace robosim;
std::mutex mutex;
gz::transport::Node node;
struct Last {
  gz::msgs::Image m;
  int count = 0;
};
std::map<std::string, Last> last;
rs_world *w = nullptr;
std::string out_folder;

std::string Tell(const char *what, const std::string &words) {
  char answer[2048] = "";
  if (rs_tell(w, what, words.c_str(), answer, sizeof answer)) std::fprintf(stderr, "%s %s: %s\n", what, words.c_str(), answer), std::exit(1);
  return answer;
}
bool Refused(const std::string &words) {
  char answer[2048] = "";
  return rs_tell(w, "camera", words.c_str(), answer, sizeof answer) != 0;
}
// Runs for a second, so that a picture of the new state has come.
void Run() {
  CHECK(!rs_step(w, 100));
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
}
// The mean of 9 x 9 pixels where the plate at x, y is seen: the camera looks down, up in its picture is +x, left is +y.
double At(const std::string &topic, double x, double y, double *spread = nullptr) {
  std::lock_guard lock(mutex);
  const auto &m = last[topic].m;
  const double focal = m.width() / 2.0 / std::tan(M_PI / 6);
  const int u = static_cast<int>(m.width() / 2.0 - y * focal / 9.95), v = static_cast<int>(m.height() / 2.0 - x * focal / 9.95);
  double sum = 0, squares = 0;
  for (int j = v - 4; j <= v + 4; ++j)
    for (int i = u - 4; i <= u + 4; ++i) {
      uint16_t value;
      std::memcpy(&value, m.data().data() + 2 * (static_cast<size_t>(j) * m.width() + static_cast<size_t>(i)), 2);
      sum += value, squares += double{1} * value * value;
    }
  if (spread) *spread = std::sqrt(squares / 81 - sum * sum / 81 / 81) / 100;
  return sum / 81 / 100;  // kelvin, or percent of 655.35
}
void Save(const std::string &topic, const std::string &name) {
  std::lock_guard lock(mutex);
  const auto &m = last[topic].m;
  if (FILE *f = std::fopen((out_folder + "/" + name + ".ppm").c_str(), "wb")) {
    std::fprintf(f, "P6 %u %u 255\n", m.width(), m.height());
    std::fwrite(m.data().data(), 1, m.data().size(), f), std::fclose(f);
  }
}
}  // namespace

int main(int argc, char **argv) {
  CHECK(argc == 4);
  out_folder = argv[3];

  // Planck: a black body at 300 K sends 38 % of sigma T^4 / pi at 8 to 14 um and 1.3 % at 3 to 5 um.
  const double all = 5.670374e-8 * std::pow(300, 4) / M_PI;
  std::printf("glow at 300 K: LWIR %.4f, MWIR %.4f of all\n", GlowOf(Band::kLwir).Radiance(300) / all, GlowOf(Band::kMwir).Radiance(300) / all);
  CHECK(std::fabs(GlowOf(Band::kLwir).Radiance(300) / all - 0.376) < 0.005 && std::fabs(GlowOf(Band::kMwir).Radiance(300) / all - 0.0128) < 0.0005);
  for (double t : {200.5, 288.15, 306.7, 900.3})
    for (Band b : {Band::kMwir, Band::kLwir}) CHECK(std::fabs(GlowOf(b).Kelvin(GlowOf(b).Radiance(t)) - t) < 1e-3);

  char err[512] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  w = rs_open(&config, err, sizeof err);
  if (!w) std::fprintf(stderr, "%s\n", err);
  CHECK(w);
  for (const std::string topic : {"/nir", "/swir", "/mwir", "/lwir", "/sky", "/nir/colored", "/swir/colored", "/mwir/colored", "/lwir/colored", "/sky/colored"})
    CHECK(node.Subscribe<gz::msgs::Image>(topic, [topic](const gz::msgs::Image &m) { std::lock_guard l(mutex); last[topic].m = m, ++last[topic].count; }));
  std::this_thread::sleep_for(std::chrono::milliseconds(700));
  Tell("temperature", "ground=20 humidity=0.5");
  Tell("wind", "speed=0");

  // A clear day at noon.
  Run();
  for (const auto &[topic, one] : last) std::printf("%s: %d pictures of %u x %u\n", topic.c_str(), one.count, one.m.width(), one.m.height());
  for (const auto &[topic, one] : last) CHECK(one.count >= 5);
  const auto show = [](const char *name, const char *when) {
    std::printf("%-6s %-10s ground %6.1f  grass %6.1f  white %6.1f  metal %6.1f  hot %6.1f  shade %6.1f\n", name, when, At(name, 2, 3.5), At(name, 3, 0), At(name, 0, -0.6), At(name, -3, 0), At(name, 3, -3), At(name, 0, 1.9));
  };
  for (const char *name : {"/nir", "/swir", "/mwir", "/lwir"}) show(name, "noon"), Save(std::string(name) + "/colored", std::string(name + 1) + "_noon");
  Save("/sky/colored", "sky_noon");
  // Heat: dark ground is hottest, plants evaporate water, white paint stays cool, shade is near the air.
  const double ground = At("/lwir", 2, 3.5), grass = At("/lwir", 3, 0), white = At("/lwir", 0, -0.6), metal = At("/lwir", -3, 0), hot = At("/lwir", 3, -3);
  CHECK(ground > 308 && ground < 338 && grass > 293 && grass < ground - 10 && white < ground - 12 && white > 288);
  // Bare metal shows the cold sky; a body of 360 K looks a little colder than it is, since its skin is not quite black.
  CHECK(metal < white - 15);
  CHECK(hot > 350 && hot < 360);
  std::printf("what works: %.1f K above the ground beside it (20)\n", At("/lwir", -3, 3) - ground);
  CHECK(At("/lwir", -3, 3) - ground > 17 && At("/lwir", -3, 3) - ground < 20.5);  // its skin is not quite black
  // Another detector behind the same lens, and back.
  const std::string nir = Tell("camera", "camera=eyes/lwir reset band=nir gain=manual high=100");
  Run();
  {
    // This model stores light in 8 bits, and as an eye takes it.
    std::lock_guard lock(mutex);
    const auto &m = last["/lwir"].m;
    CHECK(m.pixel_format_type() == gz::msgs::PixelFormatType::L_INT8);
    const double seen = std::pow(static_cast<uint8_t>(m.data()[m.data().size() / 2 + m.width() / 2]) / 255.0, 2.2);
    uint16_t value;
    std::memcpy(&value, last["/nir"].m.data().data() + m.data().size() + m.width(), 2);
    std::printf("%s\nlwir as nir: %.4f, nir: %.4f\n", nir.c_str(), seen, value / 65535.0);
    CHECK(std::fabs(seen - value / 65535.0) < 0.03);
  }
  CHECK(nir.find("band=nir") != std::string::npos && nir.find("lamp=0") != std::string::npos);
  CHECK(Tell("camera", "camera=eyes/lwir band=mwir").find("gain=auto") != std::string::npos && Tell("camera", "camera=far/sky band=mwir").find("netd=0.025") != std::string::npos);
  Run();
  std::printf("mwir: %.2f and %.2f K\n", At("/lwir", 0, -0.6), At("/mwir", 0, -0.6));
  CHECK(std::fabs(At("/lwir", 0, -0.6) - At("/mwir", 0, -0.6)) < 1.5);  // kelvin in both
  const std::string back = Tell("camera", "camera=eyes/lwir reset");
  CHECK(back.find("band=lwir") != std::string::npos && back.find("fov=60") != std::string::npos && back.find("gain=auto") != std::string::npos);
  Tell("camera", "camera=far/sky reset"), Run();

  // The sun shines from the south at 53 degrees: the shadow of the roof at y = -2 lies at y = 1.
  CHECK(At("/lwir", 0, 1.9) < ground - 10);
  CHECK(At("/mwir", 3, -3) > 354 && At("/mwir", 3, -3) < 361);
  // In MWIR some sun is reflected on top of the heat.
  CHECK(At("/mwir", 2, 3.5) > ground - 2);
  // Light: a plant is brighter than dark ground in NIR by far, and brighter there than in SWIR.
  CHECK(At("/nir", 3, 0) > 4 * At("/nir", 2, 3.5) && At("/nir", 3, 0) > 1.4 * At("/swir", 3, 0));
  CHECK(At("/nir", 0, 1.9) < 0.4 * At("/nir", 2, 3.5));
  CHECK(std::fabs(At("/nir", 3, -3) / At("/nir", 2, 3.5) - 1) < 0.1);  // heat of 360 K is not seen there

  double spread = 0;
  At("/lwir", 3, -3, &spread);
  std::printf("noise of LWIR: %.3f K (0.06)\n", spread);
  CHECK(std::fabs(spread - 0.06) < 0.02);

  // The sky: cold above, as warm as the air at the edge, warmer with clouds.
  const auto sky = [](int row) {
    std::lock_guard lock(mutex);
    double sum = 0;
    for (int i = 40; i < 120; ++i) {
      uint16_t v;
      std::memcpy(&v, last["/sky"].m.data().data() + 2 * (row * 160 + i), 2), sum += v / 100.0;
    }
    return sum / 80;
  };
  const double above = sky(2), edge = sky(79);
  std::printf("sky: %.1f K at 44 degrees, %.1f K at the edge\n", above, edge);
  CHECK(above > 200 && above < 262 && std::fabs(edge - 293) < 6);
  Tell("weather", "clouds=1"), Run();
  std::printf("sky with clouds: %.1f K\n", sky(2));
  CHECK(sky(2) > above + 15 && At("/lwir", 2, 3.5) < ground - 10);

  // A clear night: what sees the sky is colder than the air, what lies below a roof is not; no light but that of the lamp.
  Tell("weather", "clouds=0"), Tell("temperature", "sun=yes hour=0 month=6"), Run();
  for (const char *name : {"/nir", "/swir", "/mwir", "/lwir"}) show(name, "midnight"), Save(std::string(name) + "/colored", std::string(name + 1) + "_night");
  const double cold = At("/lwir", 2, 3.5);
  CHECK(cold < 291.5 && cold > 280);
  CHECK(At("/nir", -3, 0) > 3 * At("/nir", 3, 0));
  // Its own lamp lights the plates up.
  Tell("camera", "camera=eyes/nir gain=auto lamp=100"), Run();
  Save("/nir/colored", "nir_night_lamp");
  CHECK(At("/nir", 3, 0) > 50);
  CHECK(At("/nir", 0, -0.6) > 2 * At("/nir", 2, 3.5));

  // Fog of 100 m: over 10 m nothing changes much, the sky is gone; long waves go through haze of 5 km better than short ones.
  Tell("weather", "visibility=100"), Run();
  std::printf("sky in fog: %.1f K\n", sky(2));
  CHECK(std::fabs(sky(2) - 293) < 1.5);
  Air air;
  air.kelvin = 293, air.extinction = 3.912 / 5000;
  const auto through = [&](Band b) { return Outdoors(b, air, 293).Through(2000); };
  std::printf("2 km through haze of 5 km: NIR %.2f SWIR %.2f MWIR %.2f LWIR %.2f (seen by eye 0.21)\n", through(Band::kNir), through(Band::kSwir), through(Band::kMwir), through(Band::kLwir));
  CHECK(through(Band::kNir) > 0.21 && through(Band::kSwir) > through(Band::kNir) && through(Band::kLwir) > through(Band::kNir));

  // Settings.
  const std::string told = Tell("camera", "camera=eyes/lwir zoom=2 palette=white_hot low=10 high=40");
  std::printf("%s\n", told.c_str());
  CHECK(told.find("fov=32.2") != std::string::npos && told.find("gain=manual low=10 high=40") != std::string::npos);
  CHECK(Refused("camera=eyes/lwir palette=pink") && Refused("camera=eyes/lwir lamp=5") && Refused("camera=eyes/lwir low=50 high=40") && Refused("camera=eyes/lwir band=nir lamp=-1") && Refused("camera=eyes/lwir band=radio") && Refused("camera=eyes/lwir f_number=2"));

  CHECK(Tell("camera", "").find("eyes/swir") != std::string::npos);
  rs_close(w);
  std::printf("ok\n");
}

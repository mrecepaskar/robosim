// The cameras for labels, boxes and heat against what Gazebo Harmonic published for the same world.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <mutex>
#include <string>
#include <thread>

#include <gz/msgs/annotated_axis_aligned_2d_box_v.pb.h>
#include <gz/msgs/annotated_oriented_3d_box_v.pb.h>
#include <gz/msgs/camera_info.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/transport/Node.hh>

#include "robosim/core.h"

#define CHECK(ok) \
  do { if (!(ok)) { std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #ok); std::exit(1); } } while (0)

namespace {
std::mutex mutex;
gz::transport::Node node;
template <typename T>
struct Last {
  T m;
  int count = 0;
  explicit Last(const char *topic) {
    CHECK(node.Subscribe<T>(topic, [this](const T &next) { std::lock_guard l(mutex); m = next, ++count; }));
  }
};
using Pixel = std::array<uint8_t, 3>;
std::map<Pixel, int> Count(const gz::msgs::Image &m) {
  std::map<Pixel, int> out;
  for (size_t i = 0; i + 2 < m.data().size(); i += 3)
    ++out[{static_cast<uint8_t>(m.data()[i]), static_cast<uint8_t>(m.data()[i + 1]), static_cast<uint8_t>(m.data()[i + 2])}];
  return out;
}
bool Near(double a, double b, double by) { return std::fabs(a - b) <= by; }
}  // namespace

int main(int argc, char **argv) {
  CHECK(argc == 3);
  char err[512] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  rs_world *w = rs_open(&config, err, sizeof err);
  if (!w) std::fprintf(stderr, "%s\n", err);
  CHECK(w);
  Last<gz::msgs::Image> semantic("/semantic/labels_map"), instance("/instance/labels_map"), colored("/instance/colored_map"), heat("/heat");
  Last<gz::msgs::CameraInfo> info("/instance/camera_info");
  Last<gz::msgs::AnnotatedAxisAligned2DBox_V> visible("/visible"), full("/full");
  Last<gz::msgs::AnnotatedOriented3DBox_V> solid("/solid");
  std::this_thread::sleep_for(std::chrono::milliseconds(700));
  for (int i = 0; i < 5; ++i) CHECK(!rs_step(w, 100));
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  std::lock_guard l(mutex);

  CHECK(semantic.count >= 4 && instance.count && colored.count && heat.count && info.count && visible.count && full.count && solid.count);
  auto n = Count(semantic.m);
  std::printf("pixels: %d with label 40, %d with label 7 (Gazebo: 1018, 507)\n", n[{40, 40, 40}], n[{7, 7, 7}]);
  CHECK(n.size() == 3 && Near(n[{40, 40, 40}], 1018, 15) && Near(n[{7, 7, 7}], 507, 10));
  n = Count(instance.m);
  std::printf("pixels: %d of the first, %d of the second box (Gazebo: 840, 178)\n", n[{1, 0, 40}], n[{2, 0, 40}]);
  CHECK(n.size() == 4 && Near(n[{1, 0, 40}], 840, 12) && Near(n[{2, 0, 40}], 178, 10) && Near(n[{1, 0, 7}], 507, 10));
  CHECK(Count(colored.m).size() == 4);
  CHECK(Near(info.m.intrinsics().k(0), 146.439018, 1e-5) && info.m.intrinsics().k(2) == 80);

  CHECK(heat.m.pixel_format_type() == gz::msgs::PixelFormatType::L_INT16 && heat.m.step() == 320);
  const auto kelvin = [&](int x, int y) { uint16_t v; std::memcpy(&v, heat.m.data().data() + 2 * (y * 160 + x), 2); return v / 100.0; };
  std::printf("kelvin: %.2f %.2f %.2f %.2f\n", kelvin(55, 60), kelvin(110, 50), kelvin(83, 80), kelvin(2, 2));
  CHECK(Near(kelvin(55, 60), 310, 0.011) && Near(kelvin(110, 50), 350.5, 0.011) && Near(kelvin(83, 80), 290, 0.011) && Near(kelvin(2, 2), 290, 0.011));

  const double seen[3][4] = {{40, 46, 71, 73}, {64, 46, 81, 62}, {99, 37, 123, 61}};
  const double whole[3][4] = {{40.35, 46.24, 71.88, 73.76}, {64.49, 46.22, 81.72, 63.45}, {98.73, 36.84, 124.50, 62.09}};
  CHECK(visible.m.annotated_box_size() == 3 && full.m.annotated_box_size() == 3 && solid.m.annotated_box_size() == 3);
  for (int i = 0; i < 3; ++i)
    for (const auto *m : {&visible.m, &full.m}) {
      const auto &b = m->annotated_box(i).box();
      const double *t = m == &full.m ? whole[i] : seen[i];
      std::printf("box %d: %.1f %.1f %.1f %.1f (Gazebo: %.1f %.1f %.1f %.1f)\n", i, b.min_corner().x(), b.min_corner().y(), b.max_corner().x(), b.max_corner().y(), t[0], t[1], t[2], t[3]);
      CHECK(Near(b.min_corner().x(), t[0], 1.01) && Near(b.min_corner().y(), t[1], 1.01) && Near(b.max_corner().x(), t[2], 1.01) && Near(b.max_corner().y(), t[3], 1.01));
      CHECK(m->annotated_box(i).label() == (i == 2 ? 7u : 40u));
    }
  const double middle[3][3] = {{-1, 0, -6}, {-0.4, 0.3, -9}, {1.5, 0.5, -7}};
  for (int i = 0; i < 3; ++i) {
    const auto &b = solid.m.annotated_box(i).box();
    CHECK(Near(b.center().x(), middle[i][0], 1e-6) && Near(b.center().y(), middle[i][1], 1e-6) && Near(b.center().z(), middle[i][2], 1e-6));
    CHECK(Near(b.boxsize().x(), i == 2 ? 1.2 : 1, 1e-6) && Near(b.boxsize().z(), i == 2 ? 1.2 : 1, 1e-6));
  }
  const auto &q = solid.m.annotated_box(0).box().orientation();
  const double dot = -0.36075 * q.w() + 0.36075 * q.x() - 0.60816 * q.y() - 0.60816 * q.z();
  std::printf("turned box: %.4f (1 is the same as Gazebo)\n", std::fabs(dot));
  CHECK(Near(std::fabs(dot), 1, 1e-4));
  rs_close(w);
  std::puts("labels: ok");
}

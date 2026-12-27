// A plane without wheels: it waits, is lifted and thrown when its motor is told to turn, and waits again after it has landed.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <string>
#include <thread>

#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>

#include "robosim/core.h"

namespace {
int failures = 0;
void Near(const char *what, double value, double truth, double tolerance) {
  const bool ok = std::fabs(value - truth) <= tolerance;
  std::printf("%-4s %-44s %8.3f  expected %8.3f +- %g\n", ok ? "ok" : "FAIL", what, value, truth, tolerance);
  failures += !ok;
}
void True(const char *what, bool ok) {
  std::printf("%-4s %s\n", ok ? "ok" : "FAIL", what);
  failures += !ok;
}
rs_world *w = nullptr;
std::string Tell(const std::string &words, bool works = true) {
  char answer[4096] = "";
  const int r = rs_tell(w, "launch", words.c_str(), answer, sizeof answer);
  if (works == (r != 0)) std::printf("FAIL launch %s: %s\n", words.c_str(), answer), ++failures;
  return answer;
}
bool Says(const std::string &state) { return Tell("model=dart").find("state=" + state) != std::string::npos; }
rs_id Named(const char *name, rs_kind kind) {
  static rs_entity all[256];
  const size_t n = rs_entities(w, all, 256);
  for (size_t i = 0; i < n; ++i)
    if (all[i].kind == kind && std::string(all[i].name) == name) return all[i].id;
  return 0;
}
rs_pose Where(rs_id id) {
  static rs_entity_pose all[256];
  const size_t n = rs_poses(w, all, 256, nullptr);
  for (size_t i = 0; i < n; ++i)
    if (all[i].id == id) return all[i].pose;
  return {};
}
}  // namespace

int main(int argc, char **argv) {
  if (argc != 3) return 2;
  char error[512] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  w = rs_open(&config, error, sizeof error);
  if (!w) return std::fprintf(stderr, "%s\n", error), 1;
  rs_step(w, 5);
  const rs_id base = Named("base_link", RS_LINK);
  True("it is there and waits", base && Says("waits"));
  gz::transport::Node node;
  auto motor = node.Advertise<gz::msgs::Actuators>("/dart/command/motor_speed");
  gz::msgs::Actuators m;
  m.add_velocity(0);
  // With the motor off nothing happens.
  const auto run = [&](double seconds, double value, auto each) {
    m.set_velocity(0, value);
    for (int i = 0; i < int(seconds / 0.02); ++i) {
      motor.Publish(m);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      if (rs_step(w, 5) || !each()) break;
    }
  };
  const auto always = [] { return true; };
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  run(3, 0, always);
  True("still waits with the motor off", Says("waits"));
  run(4, 10, [] { return !Says("held"); });
  True("lifted once the motor turns", Says("held"));
  run(0.7, 10, always);
  rs_pose p = Where(base);
  Near("held above the ground (m)", p.p[2], 0.05 + 1.7, 0.06);
  Near("nose up (degrees)", std::asin(2 * (p.q[0] * p.q[2] - p.q[3] * p.q[1])) * -180 / M_PI, 15, 1.5);
  // Thrown: the speed when it is let go, from two places.
  run(2, 10, [] { return !Says("flies"); });
  True("thrown", Says("flies"));
  const rs_pose a = Where(base);
  rs_step(w, 5);
  const rs_pose b = Where(base);
  const double vx = (b.p[0] - a.p[0]) / 0.02, vy = (b.p[1] - a.p[1]) / 0.02, vz = (b.p[2] - a.p[2]) / 0.02;
  Near("speed (m/s)", std::sqrt(vx * vx + vy * vy + vz * vz), 14, 0.5);
  Near("direction (rad)", std::atan2(vy, vx), 0.5, 0.02);
  Near("upwards (degrees)", std::atan2(vz, std::hypot(vx, vy)) * 180 / M_PI, 14.5, 1.5);
  run(6, 10, always);
  True("not again while the motor turns", Says("flies"));
  run(4, 0, always);
  True("waits again after the landing", Says("waits"));
  // By hand, otherwise than its model says.
  True("other numbers", Tell("model=dart speed=8 pitch=30 auto=no").find("speed=8 pitch=30") != std::string::npos);
  run(3, 10, always);
  True("does not go by itself now", Says("waits"));
  Tell("model=dart now");
  run(4, 0, [] { return !Says("flies"); });
  True("goes when it is told to", Says("flies"));
  Tell("model=stone now", false), Tell("model=dart height=-3", false), Tell("model=dart colour=red", false);
  True("the list has one", Tell("").find("model=dart") == 0);
  rs_close(w);
  std::printf("%d failures\n", failures);
  return failures != 0;
}

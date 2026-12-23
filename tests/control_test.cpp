// Pause, step and reset asked for by another program, and what the sensors do after it (tests/control.sdf).
#include <atomic>
#include <chrono>
#include <cstdio>
#include <map>
#include <string>
#include <thread>
#include <vector>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/world_control.pb.h>
#include <gz/transport/Node.hh>

#include "robosim/core.h"

namespace {
int failures = 0;
void True(const std::string &what, bool ok) {
  std::printf("%-4s %s\n", ok ? "ok" : "FAIL", what.c_str());
  failures += !ok;
}
double Seconds(const rs_world *world) { return rs_sim_time_ns(world) * 1e-9; }
void Run(rs_world *world, int steps) {
  // In pieces with a little time between: the rays are traced on another thread.
  for (int i = 0; i < steps; i += 5) rs_step(world, 5), std::this_thread::sleep_for(std::chrono::milliseconds(2));
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
}
double Height(const rs_world *world) {
  std::vector<rs_entity> entities(rs_entities(world, nullptr, 0));
  rs_entities(world, entities.data(), entities.size());
  std::vector<rs_entity_pose> poses(rs_poses(world, nullptr, 0, nullptr));
  rs_poses(world, poses.data(), poses.size(), nullptr);
  for (const auto &e : entities)
    if (std::string(e.name) == "box")
      for (const auto &p : poses)
        if (p.id == e.id) return p.pose.p[2];
  return -1;
}
}  // namespace

int main(int argc, char **argv) {
  if (argc < 3) return 2;
  char err[512] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  rs_world *world = rs_open(&config, err, sizeof err);
  if (!world) return std::printf("%s\n", err), 1;

  gz::transport::Node node;
  const std::vector<std::string> topics{"imu", "magnetometer", "altimeter", "air_pressure", "air_speed", "navsat", "logical", "lidar", "labels/colored_map"};
  std::map<std::string, std::atomic<int>> heard;
  for (const auto &t : topics) {
    auto &count = heard[t];
    node.SubscribeRaw("/" + t, [&count](const char *, size_t, const gz::transport::MessageInfo &) { ++count; });
  }
  auto ask = [&](const gz::msgs::WorldControl &request) {
    gz::msgs::Boolean reply;
    bool result = false;
    return node.Request("/world/control/control", request, 3000, reply, result) && result && reply.data();
  };
  std::this_thread::sleep_for(std::chrono::milliseconds(300));

  Run(world, 500);
  const double fallen = Height(world);
  True("it ran for a second", std::abs(Seconds(world) - 1) < 0.01 && fallen < 1);
  std::map<std::string, int> before;
  for (const auto &t : topics) before[t] = heard[t].exchange(0);

  gz::msgs::WorldControl pause;
  pause.set_pause(true);
  True("pause", ask(pause));
  Run(world, 50);
  const double stood = Seconds(world);
  Run(world, 50);
  True("time stands still", Seconds(world) == stood && rs_paused(world));
  pause.set_multi_step(25);
  True("25 steps", ask(pause));
  Run(world, 50);
  True("exactly 25 steps later", std::abs(Seconds(world) - stood - 0.05) < 1e-9 && rs_paused(world));

  gz::msgs::WorldControl reset;
  reset.mutable_reset()->set_all(true);
  True("reset", ask(reset));
  Run(world, 5);
  True("it is back at the start", Seconds(world) < 0.05 && Height(world) > 4.9);
  std::printf("time %.3f, height %.2f\n", Seconds(world), Height(world));
  rs_set_paused(world, 0);
  for (auto &h : heard) h.second = 0;
  Run(world, 500);
  True("it falls again", std::abs(Height(world) - fallen) < 0.05);
  for (const auto &t : topics) {
    const int n = heard[t];
    True(t + ": " + std::to_string(before[t]) + " messages before, " + std::to_string(n) + " after", before[t] >= 45 && n >= 45);
  }
  rs_close(world);
  return failures != 0;
}

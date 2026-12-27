// The systems taken from Gazebo Jetty: drive to a pose, the pull of water on a slanting body, wheels that roll on.
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include <gz/msgs/double.pb.h>
#include <gz/msgs/pose.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/entity_wrench.pb.h>
#include <gz/transport/Node.hh>

#include "robosim/core.h"

static int failures;
static void Check(const char *what, bool ok, double got) {
  std::printf("%s %s: %.4f\n", ok ? "ok  " : "FAIL", what, got);
  failures += !ok;
}

static rs_world *w;
static rs_pose Of(const char *model, const char *link) {
  std::vector<rs_entity> all(rs_entities(w, nullptr, 0));
  rs_entities(w, all.data(), all.size());
  std::vector<rs_entity_pose> poses(rs_poses(w, nullptr, 0, nullptr));
  rs_poses(w, poses.data(), poses.size(), nullptr);
  for (const auto &m : all)
    if (!std::strcmp(m.name, model))
      for (const auto &l : all)
        if (l.parent == m.id && !std::strcmp(l.name, link))
          for (const auto &p : poses)
            if (p.id == l.id) return p.pose;
  std::printf("FAIL there is no %s/%s\n", model, link), ++failures;
  return {};
}
static double Yaw(const rs_pose &p) { return std::atan2(2 * (p.q[0] * p.q[3] + p.q[1] * p.q[2]), 1 - 2 * (p.q[2] * p.q[2] + p.q[3] * p.q[3])); }

int main(int argc, char **argv) {
  if (argc != 3) return 2;
  char err[512] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  if (!(w = rs_open(&config, err, sizeof err))) return std::printf("open failed: %s\n", err), 1;
  gz::transport::Node node;
  std::atomic<bool> reached{false};
  std::function<void(const gz::msgs::Pose &)> said = [&](const gz::msgs::Pose &) { reached = true; };
  node.Subscribe("/model/vehicle_blue/reached_pose", said);
  auto go = node.Advertise<gz::msgs::Pose_V>("/model/vehicle_blue/cmd_pose");
  auto swim = node.Advertise<gz::msgs::EntityWrench>("/world/jetty/wrench");
  auto brakes = node.Advertise<gz::msgs::Double>("/model/brakes/joint/j/cmd_vel"), rolls = node.Advertise<gz::msgs::Double>("/model/rolls/joint/j/cmd_vel");
  std::this_thread::sleep_for(std::chrono::milliseconds(700));
  rs_step(w, 10);
  gz::msgs::Pose_V to;
  auto *pose = to.add_pose();
  pose->mutable_position()->set_x(3), pose->mutable_position()->set_y(2);
  pose->mutable_orientation()->set_w(std::sqrt(0.5)), pose->mutable_orientation()->set_z(std::sqrt(0.5));
  go.Publish(to);
  gz::msgs::Double fast;
  fast.set_data(10);
  brakes.Publish(fast), rolls.Publish(fast);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  for (int i = 0; i < 300; ++i) rs_step(w, 10);
  fast.set_data(2);
  brakes.Publish(fast), rolls.Publish(fast);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  rs_step(w, 1500);
  const double a = Yaw(Of("brakes", "disc")), b = Yaw(Of("rolls", "disc"));
  rs_step(w, 100);
  const auto speed = [](double from, double to) { return std::remainder(to - from, 2 * M_PI) / 0.1; };
  const double braked = speed(a, Yaw(Of("brakes", "disc"))), rolled = speed(b, Yaw(Of("rolls", "disc")));
  Check("a joint that brakes goes on with 2 rad/s", std::fabs(braked - 2) < 0.05, braked);
  Check("one with disable_braking rolls on with 10 rad/s", std::fabs(rolled - 10) < 0.1, rolled);
  int waited = 0;
  for (; waited < 8000 && !reached; ++waited) {
    rs_step(w, 10);
    std::this_thread::sleep_for(std::chrono::milliseconds(3));  // it hears of its place by a topic, which takes true time
  }
  std::printf("  the rover took %.1f s\n", 4.6 + waited * 0.01);
  rs_pose rover = Of("vehicle_blue", "chassis");
  // It steers the middle of its axle, which lies 0.7057 m ahead of this link.
  rover.p[0] += 0.7057 * std::cos(Yaw(rover)), rover.p[1] += 0.7057 * std::sin(Yaw(rover));
  Check("the rover says that it has arrived", reached, reached);
  Check("  metres from the goal", std::hypot(rover.p[0] - 3, rover.p[1] - 2) < 0.2, std::hypot(rover.p[0] - 3, rover.p[1] - 2));
  Check("  radians from the wanted direction", std::fabs(std::remainder(Yaw(rover) - M_PI / 2, 2 * M_PI)) < 0.1, Yaw(rover) - M_PI / 2);

  // A long body that moves a little sideways turns broadside on in water without friction (Munk's moment): away from where it goes.
  gz::msgs::EntityWrench push;  // for one step
  push.mutable_entity()->set_name("fish::l"), push.mutable_entity()->set_type(gz::msgs::Entity::LINK);
  push.mutable_wrench()->mutable_force()->set_x(10000), push.mutable_wrench()->mutable_force()->set_y(2000);
  swim.Publish(push);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  const rs_pose before = Of("fish", "l");
  rs_step(w, 500);
  const rs_pose after = Of("fish", "l");
  const double slip = Yaw(after) - std::atan2(after.p[1] - before.p[1], after.p[0] - before.p[0]);
  Check("a long body in water has moved ahead, metres", after.p[0] - before.p[0] > 0.2, after.p[0] - before.p[0]);
  Check("  and turns its side to where it goes, radians", Yaw(after) < -0.02, Yaw(after));
  std::printf("  it looks %.3f rad away from its way\n", slip);
  rs_close(w);
  std::printf("%d failures\n", failures);
  return failures > 0;
}

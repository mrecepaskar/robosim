// What an IMU feels of a propeller: nothing when it stands, more the faster it turns, no push in the mean, and not when switched off.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/transport/Node.hh>

#include "robosim/core.h"

#define CHECK(ok) \
  do { if (!(ok)) { std::fprintf(stderr, "FAIL line %d: %s (%s)\n", __LINE__, #ok, err); std::exit(1); } } while (0)

int main(int argc, char **argv) {
  char err[512] = "";
  CHECK(argc == 3);
  const rs_config c{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  rs_world *w = rs_open(&c, err, sizeof err);
  CHECK(w);
  gz::transport::Node node;
  std::mutex mutex;
  std::map<std::string, std::vector<double>> up, rate;
  std::map<std::string, gz::transport::Node::Publisher> motor;
  for (const std::string name : {"shaken", "still", "plane"}) {
    CHECK(node.Subscribe<gz::msgs::IMU>("/" + name + "/imu", [&, name](const gz::msgs::IMU &m) {
      std::lock_guard lock(mutex);
      up[name].push_back(m.linear_acceleration().z()), rate[name].push_back(m.angular_velocity().x());
    }));
    motor[name] = node.Advertise<gz::msgs::Actuators>("/" + name + "/command/motor_speed");
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(500));

  struct Seen { double mean, spread; };
  const auto look = [&](const std::vector<double> &v) {
    Seen s{0, 0};
    for (double x : v) s.mean += x / double(v.size());
    for (double x : v) s.spread += (x - s.mean) * (x - s.mean) / double(v.size());
    s.spread = std::sqrt(s.spread);
    return s;
  };
  std::map<double, Seen> shaken, turned, still, plane;
  for (const double speed : {0.0, 400.0, 800.0}) {
    gz::msgs::Actuators command;
    command.add_velocity(speed);
    for (auto &[name, out] : motor) out.Publish(command);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    CHECK(!rs_step(w, 250));  // settles on the ground, and the motor gets up to speed
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    { std::lock_guard lock(mutex); up.clear(), rate.clear(); }
    for (int i = 0; i < 20; ++i) CHECK(!rs_step(w, 50));
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    std::lock_guard lock(mutex);
    CHECK(up["shaken"].size() > 900 && up["still"].size() > 900);
    shaken[speed] = look(up["shaken"]), turned[speed] = look(rate["shaken"]), still[speed] = look(up["still"]), plane[speed] = look(up["plane"]);
    std::printf("%4.0f rad/s: up %.3f +- %.3f m/s2, roll rate +- %.4f rad/s; switched off +- %.4f; plane +- %.4f\n", speed, shaken[speed].mean, shaken[speed].spread,
                turned[speed].spread, still[speed].spread, plane[speed].spread);
  }
  CHECK(shaken[0].spread < 0.01 && turned[0].spread < 0.001);
  CHECK(shaken[800].spread > 1 && shaken[800].spread < 4 && turned[800].spread > 0.02 && turned[800].spread < 0.2);
  const double more = shaken[800].spread / shaken[400].spread;
  CHECK(more > 3 && more < 5);  // the square of the speed
  CHECK(std::fabs(shaken[800].mean - 9.8) < 0.08);
  CHECK(still[800].spread < 0.05);
  CHECK(plane[0].spread < 0.01 && plane[800].spread > 0.5 && plane[800].spread > 2 * plane[400].spread);
  rs_close(w);
  std::puts("vibration: ok");
}

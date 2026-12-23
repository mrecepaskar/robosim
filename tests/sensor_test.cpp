// Every sensor that is no camera and no LiDAR against its true value (tests/sensors.sdf).
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <string>
#include <thread>

#include <gz/msgs/air_speed.pb.h>
#include <gz/msgs/altimeter.pb.h>
#include <gz/msgs/contacts.pb.h>
#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/logical_camera_image.pb.h>
#include <gz/msgs/magnetometer.pb.h>
#include <gz/msgs/navsat.pb.h>
#include <gz/msgs/wrench.pb.h>
#include <gz/transport/Node.hh>

#include "robosim/core.h"

namespace {

int failures = 0;
void Near(const char *what, double value, double truth, double tolerance) {
  const bool ok = std::fabs(value - truth) <= tolerance;
  std::printf("%-4s %-34s %12.6f  true %12.6f\n", ok ? "ok" : "FAIL", what, value, truth);
  failures += !ok;
}
void True(const char *what, bool ok) {
  if (!ok) std::printf("FAIL %s\n", what);
  failures += !ok;
}

std::mutex mutex;
gz::transport::Node node;

// The newest message of a topic, and how many came.
template <typename T>
struct Last {
  T m;
  int count = 0;
  explicit Last(const std::string &topic) {
    if (!node.Subscribe<T>(topic, [this](const T &next) { std::lock_guard l(mutex); m = next, ++count; })) std::exit(2);
  }
};

struct Basic {
  Last<gz::msgs::IMU> imu;
  Last<gz::msgs::FluidPressure> pressure;
  Last<gz::msgs::Magnetometer> field;
  Last<gz::msgs::Altimeter> altimeter;
  Last<gz::msgs::NavSat> gnss;
  explicit Basic(const std::string &model)
      : imu("/" + model + "/imu"), pressure("/" + model + "/air_pressure"), field("/" + model + "/magnetometer"),
        altimeter("/" + model + "/altimeter"), gnss("/" + model + "/navsat") {}
};

double StandardPressure(double height) { return 101325 * std::pow(1 - 0.0065 * height / 288.15, 5.25588); }

}  // namespace

int main(int argc, char **argv) {
  if (argc != 3) return 2;
  char err[512] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  rs_world *w = rs_open(&config, err, sizeof err);
  if (!w) return std::fprintf(stderr, "%s\n", err), 1;

  Basic still("still"), falling("falling"), circling("circling");
  Last<gz::msgs::IMU> arm("/arm/imu");
  Last<gz::msgs::AirSpeed> tip("/arm/air_speed");
  Last<gz::msgs::Wrench> load("/still/force_torque");
  Last<gz::msgs::Contacts> touch("/still/contact");
  Last<gz::msgs::AirSpeed> speed("/circling/air_speed");
  Last<gz::msgs::LogicalCameraImage> seen("/watcher/logical_camera");
  double sum = 0, square = 0;
  int samples = 0;
  node.Subscribe<gz::msgs::Altimeter>("/noisy/altimeter", [&](const gz::msgs::Altimeter &m) {
    std::lock_guard l(mutex);
    sum += m.vertical_position(), square += m.vertical_position() * m.vertical_position(), ++samples;
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(700));
  // Slow enough that no message is dropped on the way.
  for (int i = 0; i < 200; ++i) {
    if (rs_step(w, 10)) return 1;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  std::lock_guard l(mutex);

  const double t = still.imu.m.header().stamp().sec() + still.imu.m.header().stamp().nsec() * 1e-9;
  Near("time of the last sample", t, 2.0, 0.0101);
  Near("samples in 2 s at 100 Hz", still.imu.count, 200, 2);

  std::puts("at rest, x to the north");
  Near("accelerometer x", still.imu.m.linear_acceleration().x(), 0, 0.01);
  Near("accelerometer z", still.imu.m.linear_acceleration().z(), 9.8, 0.01);
  Near("gyroscope z", still.imu.m.angular_velocity().z(), 0, 1e-3);
  Near("barometer", still.pressure.m.pressure(), StandardPressure(488.2), 1);
  // Zurich, roughly after the World Magnetic Model. Gazebo and PX4 take it from a table with steps of 10 degrees.
  const auto &b = still.field.m.field_tesla();
  Near("compass: strength, microtesla", 1e6 * std::sqrt(b.x() * b.x() + b.y() * b.y() + b.z() * b.z()), 48.4, 1);
  Near("compass: north is x, declination", std::atan2(-b.y(), b.x()) * 180 / M_PI, 3.2, 1);
  Near("compass: inclination", std::atan2(-b.z(), std::hypot(b.x(), b.y())) * 180 / M_PI, 63.4, 1);
  Near("GNSS latitude", still.gnss.m.latitude_deg(), 47.397971, 1e-7);
  Near("GNSS longitude", still.gnss.m.longitude_deg(), 8.546164, 1e-7);
  Near("GNSS altitude", still.gnss.m.altitude(), 488.2, 0.01);
  Near("load on the joint, N", std::fabs(load.m.force().z()), 2 * 9.8, 0.05);
  Near("bending of the joint, Nm", std::hypot(load.m.torque().x(), load.m.torque().y()), 2 * 9.8 * 0.05, 0.02);
  True("contact with the ground", touch.count > 0 && touch.m.contact_size() > 0);

  std::puts("in free fall");
  const double fall = 9.8 * t * t / 2;
  const auto &f = falling.imu.m.linear_acceleration();
  Near("accelerometer", std::sqrt(f.x() * f.x() + f.y() * f.y() + f.z() * f.z()), 0, 0.01);
  Near("altimeter: height", falling.altimeter.m.vertical_position(), -fall, 0.03);
  Near("altimeter: speed", falling.altimeter.m.vertical_velocity(), -9.8 * t, 0.02);
  Near("barometer", falling.pressure.m.pressure(), StandardPressure(988 - fall), 1);
  Near("GNSS upward speed", falling.gnss.m.velocity_up(), -9.8 * t, 0.02);

  std::puts("in a circle to the left, 10 m/s and 0.5 rad/s");
  const double a = 0.5 * t, x = 20 * std::sin(a), y = 40 + 20 * (1 - std::cos(a));
  Near("gyroscope z", circling.imu.m.angular_velocity().z(), 0.5, 1e-3);
  Near("IMU heading", 2 * std::atan2(circling.imu.m.orientation().z(), circling.imu.m.orientation().w()), a, 0.01);
  Near("GNSS speed to the east", circling.gnss.m.velocity_east(), 10 * std::cos(a), 0.05);
  Near("GNSS speed to the north", circling.gnss.m.velocity_north(), 10 * std::sin(a), 0.05);
  const double phi = 47.397971 * M_PI / 180, e2 = 0.00669438, n = 6378137 / std::sqrt(1 - e2 * std::sin(phi) * std::sin(phi));
  Near("GNSS metres to the east", (circling.gnss.m.longitude_deg() - 8.546164) * M_PI / 180 * (n + 588) * std::cos(phi), x, 0.1);
  Near("GNSS metres to the north", (circling.gnss.m.latitude_deg() - 47.397971) * M_PI / 180 * (n * (1 - e2) / (1 - e2 * std::sin(phi) * std::sin(phi)) + 588), y, 0.1);
  const auto &c = circling.field.m.field_tesla();
  Near("compass turned with it", std::remainder(std::atan2(-c.y(), c.x()) * 180 / M_PI - 3.2 + 90 - a * 180 / M_PI, 360), 0, 1);
  const auto density = [](double height) { return StandardPressure(height) / (287.05 * (288.15 - 0.0065 * height)); };
  const double wind = 10 + 3 * std::cos(a);  // from the east, 3 m/s
  Near("air speed: pressure, Pa", speed.m.diff_pressure(), density(588) * wind * wind / 2, 0.1);
  Near("air speed: temperature, K", speed.m.temperature(), 288.15 - 0.0065 * 588, 0.01);

  std::puts("on an arm that turns at 2 rad/s, the IMU 1 m and the pitot tube 2 m from the axis");
  Near("gyroscope z", arm.m.angular_velocity().z(), 2, 0.01);
  Near("accelerometer x", arm.m.linear_acceleration().x(), -4, 0.05);
  const double turned = 2 * std::atan2(arm.m.orientation().z(), arm.m.orientation().w()), tube = 4 - 3 * std::sin(turned);
  Near("air speed: pressure, Pa", tip.m.diff_pressure(), density(489) * tube * tube / 2, 0.1);

  std::puts("others");
  bool found = false;
  for (const auto &m : seen.m.model())
    if (m.name() == "still") found = true, Near("logical camera: distance", m.pose().position().x(), 5, 0.01);
  True("logical camera sees the model before it", found);
  const double mean = sum / samples, deviation = std::sqrt(square / samples - mean * mean);
  std::printf("%d noisy samples\n", samples);
  Near("noise: mean", mean, 0.5, 0.1);
  Near("noise: deviation", deviation, 1, 0.08);
  rs_close(w);
  std::printf(failures ? "sensors: %d failure(s)\n" : "sensors: ok\n", failures);
  return failures != 0;
}

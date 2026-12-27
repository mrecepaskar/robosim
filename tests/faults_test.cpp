// Sensors with the errors of real ones and batteries, against what the numbers in tests/faults.sdf and physics say.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/air_speed.pb.h>
#include <gz/msgs/battery_state.pb.h>
#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/magnetometer.pb.h>
#include <gz/msgs/model.pb.h>
#include <gz/msgs/navsat.pb.h>
#include <gz/transport/Node.hh>

#include "../src/battery.hpp"
#include "../src/faults.hpp"
#include "robosim/core.h"

namespace {
using namespace robosim;
int failures = 0;
void Near(const char *what, double value, double truth, double tolerance) {
  const bool ok = std::fabs(value - truth) <= tolerance;
  std::printf("%-4s %-52s %10.4f  expected %10.4f +- %g\n", ok ? "ok" : "FAIL", what, value, truth, tolerance);
  failures += !ok;
}
void True(const char *what, bool ok) {
  std::printf("%-4s %s\n", ok ? "ok" : "FAIL", what);
  failures += !ok;
}
std::mutex mutex;
gz::transport::Node node;
template <typename T>
struct All {
  std::vector<T> m;
  explicit All(const std::string &topic) {
    if (!node.Subscribe<T>(topic, [this](const T &next) { std::lock_guard l(mutex); m.push_back(next); })) std::exit(2);
  }
  T Last() { std::lock_guard l(mutex); return m.empty() ? T{} : m.back(); }
  size_t Count() { std::lock_guard l(mutex); return m.size(); }
};
rs_world *w = nullptr;
std::string Tell(const char *what, const std::string &words, bool works = true) {
  char answer[2048] = "";
  const int r = rs_tell(w, what, words.c_str(), answer, sizeof answer);
  if (works == (r != 0)) std::printf("FAIL %s %s: %s\n", what, words.c_str(), answer), ++failures;
  return answer;
}
void Run(double seconds) {
  // In pieces, so that the messages can follow.
  for (double t = 0; t < seconds; t += 0.4) rs_step(w, 100), std::this_thread::sleep_for(std::chrono::milliseconds(8));
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
}
std::string Field(const gz::msgs::Header &h, const std::string &key) {
  for (const auto &d : h.data())
    if (d.key() == key && d.value_size()) return d.value(0);
  return "";
}
}  // namespace

int main(int argc, char **argv) {
  if (argc != 3) return 2;
  // A pack alone: 5 Ah at 25 A last 12 minutes; the voltage sags under the load and comes back; in the cold it sags more.
  Pack pack;
  Near("a full pack of 4 cells at rest (V)", (pack.Take(0, 0, 298), pack.voltage), 16.8, 0.01);
  double minutes = 0, energy = 0;
  for (; !pack.Empty() && minutes < 60; minutes += 1 / 600.0) pack.Take(370, 0.1, 298.15), energy += 370 * 0.1 / 3600;
  Near("minutes with 370 W", minutes, 11.7, 0.7);
  Near("energy (Wh; 4 x 3.7 V x 5 Ah = 74)", energy, 72, 4);
  True("the cells got warm", pack.kelvin > 302 && pack.kelvin < 335);
  // A motor that is started hard takes far too much for a moment; the pack gives what it has and goes on. For two seconds it does not.
  Pack hit;
  for (int i = 0; i < 20; ++i) hit.Take(9000, 0.01, 298.15);
  True("a short blow does not empty a pack", !hit.Empty() && hit.voltage < 11);
  for (int i = 0; i < 200; ++i) hit.Take(30000, 0.01, 298.15);
  True("a long one does", hit.Empty());
  Pack warm, cold;
  cold.kelvin = 263.15;
  warm.Take(370, 0.1, 298.15), cold.Take(370, 0.1, 263.15);
  std::printf("     370 W: %.2f V at 25 C, %.2f V at -10 C\n", warm.voltage, cold.voltage);
  True("cold cells sag more", warm.voltage < 16.65 && cold.voltage < warm.voltage - 0.4);

  // Satellites: GPS and Galileo together show 15 to 25 of them in Istanbul.
  int least = 100, most = 0;
  double worst = 0;
  for (int hour = 0; hour < 24; ++hour) {
    const auto r = ReceiveAt(41, 29, hour * 3600.0, 0, [](const Vec3 &) { return Sight::kOpen; });
    least = std::min(least, r.satellites), most = std::max(most, r.satellites), worst = std::max(worst, r.hdop);
  }
  std::printf("     over a day: %d to %d satellites, HDOP at most %.2f\n", least, most, worst);
  True("satellites over a day", least >= 10 && most <= 27 && worst < 1.3);
  const auto quiet = ReceiveAt(41, 29, 0, 0, [](const Vec3 &) { return Sight::kOpen; }), jammed = ReceiveAt(41, 29, 0, 14, [](const Vec3 &) { return Sight::kOpen; });
  True("jamming by 14 dB takes the low ones, by 25 all", jammed.satellites < quiet.satellites - 3 && ReceiveAt(41, 29, 0, 25, [](const Vec3 &) { return Sight::kOpen; }).satellites == 0);

  char err[512] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  w = rs_open(&config, err, sizeof err);
  if (!w) return std::fprintf(stderr, "%s\n", err), 1;
  All<gz::msgs::IMU> imu("/open/imu");
  All<gz::msgs::NavSat> open("/open/gps"), exact("/open/exact"), street("/street/gps"), inside("/inside/gps");
  All<gz::msgs::FluidPressure> baro("/open/baro");
  All<gz::msgs::Magnetometer> mag("/open/mag");
  All<gz::msgs::AirSpeed> pitot("/plane/pitot");
  All<gz::msgs::BatteryState> battery("/model/rotor/battery/pack/state");
  All<gz::msgs::Model> joints("/rotor/joints");
  auto motor = node.Advertise<gz::msgs::Actuators>("/rotor/command/motor_speed");
  std::this_thread::sleep_for(std::chrono::milliseconds(700));
  Tell("temperature", "ground=15"), Tell("wind", "speed=0");
  gz::msgs::Actuators full;
  full.add_velocity(800), motor.Publish(full);
  Run(2);
  std::printf("     %s\n     %s\n", Tell("sensor", "").c_str(), Tell("sensor", "sensor=street/gps").c_str());

  // IMU.
  Near("accelerometer x with a bias of 0.1", imu.Last().linear_acceleration().x(), 0.1, 1e-6);
  Near("accelerometer z", imu.Last().linear_acceleration().z(), 9.8, 1e-3);
  Near("gyroscope z with a bias of 2 deg/s", imu.Last().angular_velocity().z(), 2 * M_PI / 180, 1e-9);
  Tell("sensor", "sensor=open/imu clear accel_scale=1 accel_drift=0,0,0.01 accel_range=0.5"), Run(0.4);
  Near("accelerometer z, not more than 0.5 g", imu.Last().linear_acceleration().z(), 0.5 * 9.80665, 1e-6);
  Tell("sensor", "sensor=open/imu clear accel_scale=1 accel_drift=0,0,0.01"), Run(0.4);
  Near("accelerometer z, 1 % and 10 K below 25 C", imu.Last().linear_acceleration().z(), 9.8 * 1.01 - 0.1, 2e-3);
  Tell("sensor", "sensor=open/imu dead"), Run(0.4);
  const size_t before = imu.Count();
  Run(0.4);
  True("a dead sensor says nothing", imu.Count() == before);
  Tell("sensor", "sensor=open/imu reset"), Run(0.4);
  Near("as its model says again", imu.Last().linear_acceleration().x(), 0.1, 1e-6);
  Tell("sensor", "sensor=open/imu iron=3", false), Tell("sensor", "sensor=none dead", false), Tell("sensor", "sensor=open/imu gyro_bias=1,2", false);

  // Receivers for satellites.
  const auto meters = [](const gz::msgs::NavSat &a, double x, double *up = nullptr) {
    const double east = (a.longitude_deg() - 29) * M_PI / 180 * 6378137 * std::cos(41 * M_PI / 180) * 1.00144 - x, north = (a.latitude_deg() - 41) * M_PI / 180 * 6335439 * 1.0043;
    if (up) *up = a.altitude();
    return std::hypot(east, north);
  };
  Near("one without errors: metres beside its place", meters(exact.Last(), 200), 0, 0.05);
  Run(60);
  const auto spread = [&](All<gz::msgs::NavSat> &all, double x) {
    std::lock_guard l(mutex);
    double sum = 0;
    for (const auto &m : all.m) sum += std::pow(meters(m, x), 2);
    return std::sqrt(sum / static_cast<double>(all.m.size()));
  };
  const double free = spread(open, 200), narrow = spread(street, 0);
  std::printf("     error: %.2f m in the open with %s satellites, %.2f m between walls with %s\n", free, Field(open.Last().header(), "satellites").c_str(), narrow, Field(street.Last().header(), "satellites").c_str());
  True("in the open it is right within 2.5 m, but not exactly", free > 0.1 && free < 2.5);
  True("between high walls it sees fewer satellites and errs more", std::stoi(Field(street.Last().header(), "satellites")) < std::stoi(Field(open.Last().header(), "satellites")) - 4 && narrow > 1.3 * free);
  True("below a roof it has no fix", inside.Count() == 0);
  Tell("sensor", "sensor=open/gps clear spoof=100,0,0"), Run(0.4);
  Near("somebody else's signal: metres to the east", meters(open.Last(), 300), 0, 0.05);
  Tell("sensor", "sensor=open/gps satellites=yes jamming=30"), Run(1);
  const size_t fixes = open.Count();
  Run(1);
  True("a jammed one has no fix", open.Count() == fixes);

  // Barometer, compass, pitot tube.
  Near("barometer (Pa)", baro.Last().pressure(), 101325 * std::pow(1 - 0.0065 * 2 / 288.15, 5.25588), 0.5);
  Tell("sensor", "sensor=open/baro bias=50 drift=2"), Run(0.4);
  Near("barometer, 50 Pa and 2 Pa for each K below 25 C", baro.Last().pressure(), 101325 * std::pow(1 - 0.0065 * 2 / 288.15, 5.25588) + 50 - 20, 0.6);
  const auto field = mag.Last().field_tesla();
  Tell("sensor", "sensor=open/mag iron=0,20,0"), Run(0.4);
  Near("compass beside iron: uT to the left", (mag.Last().field_tesla().y() - field.y()) * 1e6, 20, 0.01);
  const double right = 0.5 * 1.2133 * 400;  // at 100 m
  Near("pitot tube at 20 m/s (Pa)", pitot.Last().diff_pressure(), right, 1.5);
  Tell("sensor", "sensor=plane/pitot blocked=0.5"), Run(0.4);
  Near("half blocked", pitot.Last().diff_pressure(), right / 2, 1);
  // Ice: at -5 C in fog it is closed after a minute and a half, and then shows the height instead of the speed.
  Tell("temperature", "ground=-5"), Tell("weather", "visibility=300"), Tell("sensor", "sensor=plane/pitot clear ice=yes"), Run(1);
  const double cold_air = pitot.Last().diff_pressure();
  Run(100);
  rs_pose lower{{0, 300, 50}, {1, 0, 0, 0}};
  size_t count = rs_entities(w, nullptr, 0);
  std::vector<rs_entity> entities(count);
  rs_entities(w, entities.data(), count);
  for (const auto &e : entities)
    if (std::string(e.name) == "plane") rs_set_pose(w, e.id, &lower, err, sizeof err);
  Run(0.8);
  std::printf("     pitot: %.1f Pa in clear cold air, %.1f Pa frozen and 50 m lower\n", cold_air, pitot.Last().diff_pressure());
  Near("a frozen tube 50 m lower (Pa less)", cold_air - pitot.Last().diff_pressure(), 1.31 * 9.81 * 50, 15);
  Tell("sensor", "sensor=plane/pitot heater=yes"), Run(40);
  Near("with its heater it is right again, in the denser air", pitot.Last().diff_pressure(), 0.5 * 1.3102 * 400, 1.5);

  // The battery feeds the propeller; at 800 rad/s it takes 0.016 x 8.5e-6 x 800^3 / 0.75 = 93 W.
  const auto now = battery.Last();
  std::printf("     %s\n", Tell("battery", "model=rotor").c_str());
  True("the battery gets empty", now.percentage() < 60 && now.voltage() < 16);
  Tell("battery", "model=rotor charge=1 temperature=25");
  const double speed_command = 80;
  Run(1);
  const auto fresh = battery.Last();
  const auto turns = [&] { std::lock_guard l(mutex); return joints.m.back().joint(0).axis1().velocity(); };
  const double fast = turns();
  Near("power: V x I (W)", fresh.voltage() * fresh.current(), 5 + 0.016 * 8.54858e-06 * std::pow(fast * 10, 3) / 0.75, 3);
  Near("a full battery turns the motor faster", fast, speed_command * fresh.voltage() / 15.2, 0.8);
  // A motor that fails.
  True("its motor", Tell("motor", "model=rotor").find("motors=1 motor0=\"speed=1 thrust=1 vibration=1 rpm=") != std::string::npos);
  Tell("motor", "motor=0 speed=0.5"), Run(1);
  Near("half as fast, and a little more because the battery sags less", turns(), fast / 2 + 1, 2);
  Tell("motor", "motor=0 speed=0"), Run(1);
  True("it stands still", std::fabs(turns()) < 0.5);
  Tell("motor", "motor=3 speed=0", false), Tell("motor", "motor=0 speed=2", false), Tell("motor", "motor=0 size=2", false);
  Tell("motor", "good"), Run(1);
  Near("it is good again", turns(), fast, 1);
  Tell("battery", "model=rotor charge=0.08"), Run(1);
  True("a nearly empty one slower", turns() < fast - 6);
  // PX4 hears of it, as MAVLink's BATTERY_STATUS. A real PX4 reads it in scripts/vehicle_test.py.
  const int ear = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
  sockaddr_in here{};
  here.sin_family = AF_INET, here.sin_port = htons(14280 + 211), here.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  True("a port to listen on", ::bind(ear, reinterpret_cast<sockaddr *>(&here), sizeof here) == 0);
  Tell("battery", "model=rotor px4=211"), Run(1);
  uint8_t packet[300];
  long got = 0;
  for (long n; (n = ::recv(ear, packet, sizeof packet, 0)) > 0;) got = n;
  const auto number = [&](int at, int bytes) { uint32_t v = 0; for (int i = 0; i < bytes; ++i) v |= static_cast<uint32_t>(packet[10 + at + i]) << 8 * i; return v; };
  True("PX4 is told", got == 48 && packet[0] == 0xFD && packet[1] == 36 && packet[5] == 212 && packet[7] == 147);
  if (got == 48) {
    double volts = 0;
    int cells = 0;
    for (; cells < 10 && number(10 + 2 * cells, 2) != 65535; ++cells) volts += number(10 + 2 * cells, 2) / 1000.0;
    const auto now = battery.Last();
    Near("its cells", cells, 4, 0), Near("volts", volts, now.voltage(), 0.05), Near("amperes", number(30, 2) / 100.0, now.current(), 0.1);
    Near("per cent", number(35, 1), now.percentage(), 0.6), Near("used (mAh)", number(0, 4), (now.capacity() - now.charge()) * 1000, 3);
  }
  Tell("battery", "model=rotor px4=no"), Run(0.4);
  while (::recv(ear, packet, sizeof packet, 0) > 0) {}
  Run(0.8);
  True("and no more", ::recv(ear, packet, sizeof packet, 0) < 0);
  ::close(ear);
  Run(50);
  std::printf("     %s, the propeller turns with %.1f rad/s\n", Tell("battery", "model=rotor").c_str(), turns());
  True("an empty one not at all", turns() < 1);
  Tell("battery", "model=nobody", false), Tell("battery", "model=open", false), Tell("battery", "model=plane cells=3 capacity=2.2"), Run(0.4);
  True("a model gets a battery", Tell("battery", "").find("plane") != std::string::npos);
  rs_close(w);
  std::printf(failures ? "%d failures\n" : "all ok\n", failures);
  return failures != 0;
}

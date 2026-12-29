// Radios in a world: the budget against free space by hand, a wall, topics and UDP, a jammer, saving.
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <gz/msgs/dataframe.pb.h>
#include <gz/msgs/param_v.pb.h>
#include <gz/transport/Node.hh>

#include "robosim/core.h"

namespace {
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
rs_world *w = nullptr;
std::string Tell(const std::string &words, bool works = true) {
  char answer[8192] = "";
  const int r = rs_tell(w, "radio", words.c_str(), answer, sizeof answer);
  if (works == (r != 0)) std::printf("FAIL radio %s: %s\n", words.c_str(), answer), ++failures;
  return answer;
}
double Value(const std::string &answer, const std::string &key) {
  const size_t at = (" " + answer).find(" " + key + "=");
  return at == std::string::npos ? NAN : std::atof(answer.c_str() + at + key.size() + 1);
}
void Run(double seconds) {
  for (double t = 0; t < seconds; t += 0.1) rs_step(w, 25), std::this_thread::sleep_for(std::chrono::milliseconds(3));
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
}
// The edge of a wall 60 m high whose top is 30 m above both antennas, 50 m from each: ITU-R P.526 by hand.
double Edge(double height, double before, double after, double wavelength) {
  const double v = height * std::sqrt(2 / wavelength * (1 / before + 1 / after));
  return 6.9 + 20 * std::log10(std::sqrt((v - 0.1) * (v - 0.1) + 1) + v - 0.1);
}
}  // namespace

int main(int argc, char **argv) {
  if (argc != 4) return 2;
  char error[512] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  w = rs_open(&config, error, sizeof error);
  if (!w) return std::printf("FAIL %s\n", error), 1;
  std::mutex mutex;
  std::vector<gz::msgs::Dataframe> at_b, at_c;
  gz::msgs::Param_V state;
  gz::transport::Node node;
  node.Subscribe<gz::msgs::Dataframe>("/model/b/radio/radio/received", [&](const gz::msgs::Dataframe &m) { std::lock_guard l(mutex); at_b.push_back(m); });
  node.Subscribe<gz::msgs::Dataframe>("/model/c/radio/radio/received", [&](const gz::msgs::Dataframe &m) { std::lock_guard l(mutex); at_c.push_back(m); });
  node.Subscribe<gz::msgs::Param_V>("/model/b/radio/radio/state", [&](const gz::msgs::Param_V &m) { std::lock_guard l(mutex); state = m; });
  auto send = node.Advertise<gz::msgs::Dataframe>("/model/a/radio/radio/send");
  std::this_thread::sleep_for(std::chrono::milliseconds(400));
  Run(0.2);

  True("lists the radios and what modules there are", Tell("").find("radios=\"ground a/radio b/radio c/radio\"") != std::string::npos && Tell("").find("sik_433") != std::string::npos);
  const double wavelength = 299.792458 / 2442;
  std::string ab = Tell("from=a to=b bytes=63");
  Near("distance", Value(ab, "distance"), 100, 1e-3);
  Near("power in free space, dBm", Value(ab, "power"), 19 - 20 * std::log10(4 * M_PI * 100 / wavelength), 0.01);
  Near("nothing in between", Value(ab, "blocked"), 0, 1e-9);
  Near("time in the air, ms", Value(ab, "airtime_ms"), 0.026 + 8 * (63 + 43) / 6e3, 1e-4);
  std::string ac = Tell("from=a to=c");
  Near("surfaces of the wall", Value(ac, "walls"), 2, 0);
  Near("through the wall, 10 dB for each surface", Value(ac, "blocked"), 20, 1e-6);
  Tell("air wall_loss=60");
  Near("over the wall instead", Value(Tell("from=a to=c"), "blocked"), Edge(30, 50, 50, wavelength), 0.6);
  Tell("air walls=no");
  Near("walls left out", Value(Tell("from=a to=c"), "blocked"), 0, 1e-9);
  Tell("air walls=yes wall_loss=10");

  gz::msgs::Dataframe m;
  for (int i = 0; i < 20; ++i) m.set_data("hello " + std::to_string(i)), m.set_dst_address(i < 10 ? "" : "b"), send.Publish(m), Run(0.1);
  {
    std::lock_guard l(mutex);
    Near("packets at b", static_cast<double>(at_b.size()), 20, 0);
    Near("packets at c, for all only", static_cast<double>(at_c.size()), 10, 0);
    True("with who sent it", !at_b.empty() && at_b[0].src_address() == "a" && at_b[0].data() == "hello 0");
    double rssi = 0, delay = 0;
    if (!at_b.empty())
      for (const auto &d : at_b[0].header().data()) (d.key() == "rssi" ? rssi : d.key() == "delay" ? delay : wavelength == 0 ? rssi : delay) += d.key() == "hops" ? 0 : std::atof(d.value(0).c_str());
    Near("strength at b, dBm", rssi, Value(ab, "power"), 0.3);
    True("later than it was sent, by a few milliseconds", delay > 0.0005 && delay < 0.02);
    Near("state at b tells of three others", state.param_size(), 3, 0);
  }

  // A program on b's port, another one behind the ground's.
  const int program = socket(AF_INET, SOCK_DGRAM, 0), other = socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in at{}, here{};
  at.sin_family = here.sin_family = AF_INET, at.sin_addr.s_addr = here.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  at.sin_port = htons(29651), here.sin_port = htons(29652);
  True("a port for the ground", bind(other, reinterpret_cast<sockaddr *>(&here), sizeof here) == 0);
  Tell("radio=ground to=127.0.0.1:29652");
  timeval patience{1, 0};
  setsockopt(other, SOL_SOCKET, SO_RCVTIMEO, &patience, sizeof patience), setsockopt(program, SOL_SOCKET, SO_RCVTIMEO, &patience, sizeof patience);
  char room[256];
  sendto(program, "up", 2, 0, reinterpret_cast<sockaddr *>(&at), sizeof at);
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  Run(0.2);
  sockaddr_in from{};
  socklen_t length = sizeof from;
  True("UDP over the air", recvfrom(other, room, sizeof room, 0, reinterpret_cast<sockaddr *>(&from), &length) == 2 && room[0] == 'u');
  sendto(other, "back", 4, 0, reinterpret_cast<sockaddr *>(&from), sizeof from);
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  Run(0.2);
  True("and the answer", recv(program, room, sizeof room, 0) == 4 && room[0] == 'b');
  // A module that chooses rate and power is told with every datagram how far away it should be heard.
  for (const char *who : {"a", "b", "c"}) Tell(std::string("radio=") + who + "/radio profile=esp32c5_auto");
  Tell("radio=ground profile=esp32c5_auto"), Tell("radio=b reach_first=yes");
  double strength[2], airtime[2];
  for (const int far : {0, 1}) {
    const char datagram[] = {far ? char(5000 & 255) : char(10), far ? char(5000 >> 8) : char(0), 'x', 'y', 'z'};
    sendto(program, datagram, sizeof datagram, 0, reinterpret_cast<sockaddr *>(&at), sizeof at);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    Run(0.2);
    const std::string way = Tell("from=b to=ground bytes=63");
    strength[far] = Value(way, "power"), airtime[far] = Value(way, "airtime_ms");
    if (far) True("its two bytes stay at home", recv(other, room, sizeof room, 0) == 3 && room[0] == 'x');
    else recv(other, room, sizeof room, MSG_DONTWAIT);  // may be too quiet for the ground
  }
  True("quiet and quick for the near ones", strength[0] < strength[1] - 5 && airtime[0] < 0.6 * airtime[1]);
  Near("as slow as it gets for the far ones, ms", airtime[1], 0.026 + 8 * (63 + 43) / 6e3, 1e-4);
  // For one receiver that confirms it. Nobody else is given it, and an address that nobody has is no reason to send.
  for (const char *who : {"a", "b", "c"}) Tell(std::string("radio=") + who + "/radio profile=esp32c5_5g_auto");
  Tell("radio=ground profile=esp32c5_5g_auto");
  for (const std::string &to : {std::string("ground"), std::string("nobody"), std::string("a")}) {
    const std::string datagram = std::string("\x64\x80", 2) + char(to.size()) + to + "video";
    sendto(program, datagram.data(), datagram.size(), 0, reinterpret_cast<sockaddr *>(&at), sizeof at);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    Run(0.2);
    const auto got = recv(other, room, sizeof room, MSG_DONTWAIT);
    if (to == "ground") True("a packet for one receiver", got == 5 && std::string(room, 5) == "video");
    else True("not for the ground", got < 0);
  }
  for (const char *who : {"a", "b", "c"}) Tell(std::string("radio=") + who + "/radio profile=esp32c5_6m reach_first=no");
  Tell("radio=ground profile=esp32c5_6m");
  close(program), close(other);

  // A jammer beside b, on its frequency and on another one.
  Tell("jammer=noise at=95,0,10 power=30");
  True("a jammer drowns it", Value(Tell("from=a to=b"), "loss") > 0.99);
  Tell("jammer=noise frequency=5200");
  True("but not from another band", Value(Tell("from=a to=b"), "loss") < 0.01);
  Tell("jammer=noise frequency=2442 model=c at=0,0,0");
  Near("it goes along with a model", Value(Tell("jammer=noise"), "frequency"), 2442, 0);

  Tell("radio=a power=-20");
  Near("less power, less arrives", Value(Tell("from=a to=b"), "power"), Value(ab, "power") - 39, 0.01);
  Tell("radio=a frequency=5200");
  Near("on another frequency nobody hears it", Value(Tell("from=a to=b"), "loss"), 1, 0);
  Tell("model=wall profile=sik_433 name=second");
  True("a radio for a model without one", Tell("").find("wall/second") != std::string::npos);
  Tell("radio=a power=900", false), Tell("radio=nobody", false), Tell("radio=a listen=nonsense", false), Tell("radio=a at=1,2", false), Tell("air colour=1", false), Tell("jammer=x model=nobody", false);
  Tell("radio=wall/second remove");
  Tell("air wall_loss=200");
  Tell("radio=tower place=5,5,20 profile=rfd900x");

  // Where the way does not matter: saved and opened again.
  Run(0.1);
  if (rs_save(w, argv[3], error, sizeof error)) return std::printf("FAIL save: %s\n", error), 1;
  rs_close(w);
  config.world_file = argv[3];
  w = rs_open(&config, error, sizeof error);
  if (!w) return std::printf("FAIL reopen: %s\n", error), 1;
  Run(0.1);
  True("the saved world knows the new radio", Tell("radio=tower").find("profile=rfd900x") != std::string::npos && Value(Tell("radio=tower"), "power") == 30);
  Near("and the air", Value(Tell("air"), "wall_loss"), 200, 0);
  True("and the jammer", Tell("jammer=noise").find("model=c") != std::string::npos);
  rs_close(w);
  std::printf(failures ? "%d failures\n" : "all right\n", failures);
  return failures != 0;
}

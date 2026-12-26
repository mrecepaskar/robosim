// Vehicles that drive by themselves: how near they stay to their way, how fast they are, and that they stop before a wall.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <regex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "robosim/core.h"

#define CHECK(ok) \
  do { if (!(ok)) { std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #ok); std::_Exit(1); } } while (0)

namespace {
rs_world *w = nullptr;
std::string Tell(const std::string &words, bool works = true) {
  char answer[4096] = "";
  const int r = rs_tell(w, "route", words.c_str(), answer, sizeof answer);
  if (works == (r != 0)) std::fprintf(stderr, "route %s: %s\n", words.c_str(), answer), std::_Exit(1);
  return answer;
}
double Value(const std::string &answer, const std::string &key) {
  std::smatch m;
  if (!std::regex_search(answer, m, std::regex("(^| )" + key + "=([-0-9.e]+)"))) std::fprintf(stderr, "no %s in %s\n", key.c_str(), answer.c_str()), std::_Exit(1);
  return std::atof(m[2].str().c_str());
}
// The commands travel over a topic; the pauses give them the time that a real clock would.
void Run(double seconds) {
  for (int i = 0; i < std::lround(seconds / 0.05); ++i) {
    CHECK(!rs_step(w, 25));
    std::this_thread::sleep_for(std::chrono::microseconds(400));
  }
}
}  // namespace

int main(int argc, char **argv) {
  std::setvbuf(stdout, nullptr, _IOLBF, 0);
  CHECK(argc == 4 || argc == 5);
  const std::string car = argc > 4 ? argv[4] : "robosim_van";
  char err[512] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  w = rs_open(&config, err, sizeof err);
  if (!w) std::fprintf(stderr, "%s\n", err);
  CHECK(w);
  CHECK(!rs_step(w, 250));
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  CHECK(Tell("") == "routes=\"" + car + "\"");

  // Two rounds of 200 m less what the corners cut off.
  double most = 0, fastest = 0, slowest = 1e9, driven = 0, x = NAN, y = 0;
  int rounds = 0;
  double before = 0;
  for (double t = 0; t < 75; t += 0.25) {
    Run(0.25);
    const std::string a = Tell("model=" + car);
    const double along = Value(a, "along"), nx = Value(a, "x"), ny = Value(a, "y");
    if (along < before - 50) ++rounds;
    before = along;
    const double v = std::hypot(nx - x, ny - y) / 0.25;
    if (std::isfinite(v)) driven += v * 0.25;
    x = nx, y = ny;
    if (t > 6) most = std::max(most, Value(a, "off")), fastest = std::max(fastest, v), slowest = std::min(slowest, v);
  }
  std::printf("%s: %d rounds, %.0f m, at most %.2f m beside its way of %.0f m, %.1f to %.1f m/s\n", car.c_str(), rounds, driven, most, Value(Tell("model=" + car), "length"), slowest, fastest);
  CHECK(rounds >= 2 && most < 0.8 && fastest > 9 && fastest < 10.6 && slowest > 3);

  // Another way while it drives, with a wall in it.
  Tell("model=" + car + " points=\"0,60 60,60\" loop=no speed=8");
  Tell("model=cart points=\"0,-20 5,-20 5,-15\" speed=0.8 loop=no");
  double wall = 0;
  for (int i = 0; i < 160; ++i) {
    Run(0.25);
    wall = std::max(wall, Value(Tell("model=" + car), "x"));
  }
  const std::string at_wall = Tell("model=" + car), there = Tell("model=cart");
  std::printf("%s\n%s\n", at_wall.c_str(), there.c_str());
  CHECK(at_wall.find("state=waits before=wall") != std::string::npos && Value(at_wall, "y") > 55);
  CHECK(wall < 29.5 - 2.4 && wall > 24);  // its nose is 2.4 m before its middle
  CHECK(there.find("state=there") != std::string::npos && std::hypot(Value(there, "x") - 5, Value(there, "y") + 15) < 0.15);

  // The wall goes away, and it goes on.
  {
    std::vector<rs_entity> all(rs_entities(w, nullptr, 0));
    rs_entities(w, all.data(), all.size());
    for (const rs_entity &e : all)
      if (e.kind == RS_MODEL && !std::strcmp(e.name, "wall")) CHECK(!rs_remove(w, e.id, err, sizeof err));
  }
  Run(14);
  const std::string end = Tell("model=" + car);
  std::printf("%s\n", end.c_str());
  CHECK(end.find("state=there") != std::string::npos && end.find("before=") == std::string::npos && std::hypot(Value(end, "x") - 60, Value(end, "y") - 60) < 0.7);

  // What is wrong, and what is kept.
  Tell("points=\"0,0 1,1\"", false), Tell("model=cart points=\"0,0\"", false), Tell("model=cart points=\"0;0 1;1\"", false), Tell("model=cart speed=fast", false), Tell("stop=nobody", false);
  Tell("model=wall2 points=\"0,0 9,9\"");
  Run(0.2);
  CHECK(Tell("model=wall2").find("there is no model wall2") != std::string::npos);
  Tell("stop=wall2"), Tell("stop=" + car);
  Run(0.1);
  const std::string saved = std::string(argv[3]) + "/routes_saved.sdf";
  CHECK(!rs_save(w, saved.c_str(), err, sizeof err));
  std::stringstream text;
  text << std::ifstream(saved).rdbuf();
  CHECK(text.str().find("robosim:route") != std::string::npos && text.str().find("0,-20 5,-20 5,-15") != std::string::npos && text.str().find("0,0 60,0") == std::string::npos);
  rs_close(w);
  std::puts("routes: ok");
}

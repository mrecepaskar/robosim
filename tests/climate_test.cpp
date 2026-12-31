// The temperature: over time and with height, what falls at it, what lies on the ground, what barometers and propellers feel,
// the moving sun; the states of the sky; and that all of it is set, asked for and saved with words.
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <thread>

#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/transport/Node.hh>

#include "../src/climate.hpp"
#include "../src/clouds.hpp"
#include "../src/words.hpp"
#include "robosim/core.h"

static int failures = 0;
static void Check(const char *what, bool ok, const std::string &more = "") {
  std::printf("%s %s %s\n", ok ? "ok  " : "FAIL", what, more.c_str());
  failures += !ok;
}
static void Near(const char *what, double got, double want, double tolerance) {
  std::printf("%s %s: %.5g, wanted %.5g +- %.2g\n", std::fabs(got - want) <= tolerance ? "ok  " : "FAIL", what, got, want, tolerance);
  failures += !(std::fabs(got - want) <= tolerance);
}

static char told[4096];
static rs_world *world;
static bool Tell(const char *what, const char *words) {
  const bool ok = rs_tell(world, what, words, told, sizeof told) == 0;
  if (!ok) std::printf("     refused: %s\n", told);
  rs_step(world, 0);
  return ok;
}
static std::string Said(const std::string &key) {
  for (const auto &w : robosim::Words(told))
    if (w.key == key) return w.text;
  return "?";
}
static rs_air Air(double z) {
  const double place[3] = {0, 0, z};
  rs_air a;
  rs_air_at(world, place, &a);
  return a;
}
static rs_environment Now() {
  rs_environment e;
  rs_get_environment(world, &e);
  return e;
}

int main(int argc, char **argv) {
  if (argc < 4) return 2;
  using namespace robosim;
  {  // The same June noon: the sun stands high in Ankara, low in the far south; "latitude" gives a world another one.
    ClimateSettings s;
    s.month = 6;
    s.hour = 12;
    s.sun = true;
    s.latitude = 40;
    ClimateClock north;
    north.Set(s, "");
    s.latitude = -40;
    ClimateClock south;
    south.Set(s, "");
    Near("the latitude that was given", north.Latitude(), 40, 1e-9);
    Check("and it is told", north.Tell().find("latitude=40") != std::string::npos, north.Tell());
    double up[3], low[3];
    north.SunWay(up);
    south.SunWay(low);
    Check("the sun of June is higher in the north", up[2] < low[2] - .3);
  }
  for (const bool given : {true, false}) {  // A shower on its way over dry land: wet behind it, dry before it, and dry again after some hours.
    ClimateClock clock;
    ClimateSettings s;
    s.given = given, s.ground = 15;
    clock.Set(s, "");
    rs_weather w{};
    w.rain = 6, w.wet = given ? 0 : 1;
    clock.Restart(w);
    auto map = std::make_shared<Showers::Map>();
    map->fill(0);
    for (int y = 30; y < 34; ++y)
      for (int x = 30; x < 34; ++x) (*map)[y * Showers::kSide + x] = 255;  // 1600 m wide
    Showers falls;
    falls.map = map, falls.layer = 0, falls.period = 25600, falls.base = 1000, falls.drift[0] = falls.drift[1] = -12800, falls.speed[0] = 5;
    const double middle[3] = {0, 0, 0};
    const auto wet = [&](double x, double y) { return clock.Ground() ? clock.Ground()->At(x, y)[0] : -1; };
    clock.Step(0, 0, w), clock.Lie(0, w, falls);
    Near("the shower stands over the origin", falls.Share(middle), 1, 1e-9);
    Near("wet below it", wet(0, 0), 1, 0.01);
    Near("and where it came from", wet(-3000, 0), 1, 0.2);
    Near("dry where it goes", wet(3000, 0), 0, 1e-6);
    Near("and beside its way", wet(0, 3000), 0, 1e-6);
    for (int t = 1; t <= 600; ++t) falls.drift[0] += 5, clock.Step(t, 1, w), clock.Lie(1, w, falls);
    Near("ten minutes later it is wet there, too", wet(3000, 0), 1, 0.01);
    Near("the number for all is that of the wettest place", clock.At(0, w).wet, 1, 0.01);
    w.rain = 0, w.wet = clock.At(0, w).wet, clock.SetGround(w);
    falls = Showers{};
    clock.Step(601, 1, w), clock.Lie(1, w, falls);
    Near("after the rain it stays", wet(3000, 0), 1, 0.05);
    Near("where it was", wet(0, 3000), 0, 1e-6);
    {  // A second shower elsewhere has come along, too, and the first one's way is still wet.
      ClimateClock two = clock;
      rs_weather again = w;
      again.rain = 6;
      Showers other;
      other.map = map, other.layer = 0, other.period = 25600, other.base = 1000, other.drift[0] = -12800, other.drift[1] = -12800 + 4000, other.speed[0] = 5;
      two.SetGround(again), two.Step(602, 1, again), two.Lie(1, again, other);
      Near("a second shower wets its own way at once", std::min(two.Ground()->At(0, 4000)[0], two.Ground()->At(-3000, 4000)[0]), 1, 0.2);
      Near("the way of the first is still wet", two.Ground()->At(3000, 0)[0], 1, 0.05);
    }
    if (given) {
      for (int t = 1; t <= 60; ++t) clock.Step(601 + 300 * t, 300, w), clock.Lie(300, w, falls);
      Near("five hours later all is dry", clock.At(0, w).wet, 0, 1e-9);
      Near("everywhere", clock.GroundVersion(), 0, 1e-9);
    }
  }
  {  // The clock alone: a day with a mean of 5 and a swing of 10 degrees.
    ClimateClock clock;
    ClimateSettings s;
    s.given = true, s.ground = 5, s.swing = 10, s.hour = 3, s.day = 2400;
    clock.Set(s, "");
    rs_weather rain{};
    rain.rain = 2, rain.wet = 1;
    clock.Restart(rain);
    Near("coldest at three in the morning", clock.Step(0, 0, rain).ground - 273.15, -5, 1e-9);
    Near("then all of it is snow", clock.At(0, rain).snow, 2, 1e-9);
    Near("the same amount of water, none of it rain", clock.At(0, rain).rain, 0, 1e-9);
    for (double t = 0; t < 300; t += 0.5) clock.Step(t, 0.5, rain);
    Near("after three hours of snow the ground is white", clock.At(0, rain).snow_cover, 1, 1e-9);
    for (double t = 300; t < 1200; t += 0.5) clock.Step(t, 0.5, rain);
    Near("warmest at three in the afternoon", clock.Now().ground - 273.15, 15, 0.01);
    Near("rain", clock.At(0, rain).rain, 2, 1e-9);
    Near("the snow has melted", clock.At(0, rain).snow_cover, 0, 1e-9);
    Near("the ground is wet", clock.At(0, rain).wet, 1, 1e-9);
    Near("3 km higher it snows all the same", clock.At(3000, rain).snow, 2, 1e-9);
    Near("at 1 degree both fall", clock.At(14.0 / 0.0065, rain).rain, 1, 0.01);
    double way[3];
    s.hour = 12, s.month = 6.2, s.sun = true, s.day = 86400;
    clock.SetPlace(0, 47.4);
    clock.Set(s, ""), clock.Step(0, 0, rain), clock.SunWay(way);
    Near("the sun at noon in June, Zurich, degrees", std::asin(-way[2]) * 180 / M_PI, 66, 0.5);
    Check("it stands in the south", way[1] > 0 && std::fabs(way[0]) < 1e-9);
    clock.Step(6 * 3600, 0, rain), clock.SunWay(way);
    Check("in the evening it shines from the west", way[0] > 0.8 && way[2] < 0);
    const auto air = ClimateNow::Standard(0);
    Near("standard atmosphere, 2 km, Pa", air.Pressure(2000), 79495, 30);
    Near("its density, kg/m3", air.Density(2000), 1.0065, 0.0005);
  }

  char err[512] = "";
  rs_config config{RS_ABI_VERSION, argv[1], argv[2], nullptr};
  world = rs_open(&config, err, sizeof err);
  if (!world) return std::printf("FAIL %s\n", err), 1;
  rs_step(world, 5);
  Near("the world file: 6 degrees on the ground", Now().temperature, 6, 0.01);
  Near("0.65 degrees less 100 m up", Air(100).temperature, 5.35, 0.01);
  Near("rain", Now().weather.rain, 3, 1e-6);
  Near("snow on the mountain, 1.3 km up", Air(1300).snow, 3, 1e-6);

  gz::transport::Node node;
  std::atomic<double> pressure{0}, degrees{-99};
  std::function<void(const gz::msgs::FluidPressure &)> on_pressure = [&](const auto &m) { pressure = m.pressure(); };
  std::function<void(const gz::msgs::Double &)> on_degrees = [&](const auto &m) { degrees = m.data(); };
  node.Subscribe("/baro", on_pressure);
  node.Subscribe("/world/climate/temperature/now", on_degrees);
  const auto run = [&](int steps) { for (int i = 0; i < steps; i += 10) rs_step(world, 10), std::this_thread::sleep_for(std::chrono::microseconds(300)); };
  run(1500);
  Near("the barometer at 200 m", pressure, 101325 * std::pow((279.15 - 1.3) / 279.15, 5.2558), 3);
  Near("the topic of the temperature", degrees, 6, 0.01);

  // Two rotors spin equally fast, tied to scales; the thrust follows the density of the air.
  const auto push = [&] { run(400); return pressure.load(); };
  Check("words set it", Tell("temperature", "ground=-10 pressure=1030"), told);
  Near("-10 degrees now", Now().temperature, -10, 0.01);
  Check("below zero it snows and does not rain", Now().weather.rain == 0 && std::fabs(Now().weather.snow - 3) < 1e-6);
  Near("a high has more pressure", push(), 103000 * std::pow((263.15 - 1.3) / 263.15, 5.2558), 4);
  Near("cold air is dense, kg/m3", Air(0).density, 103000 / (287.053 * 263.15), 1e-4);

  const double start = rs_sim_time_ns(world) * 1e-9;
  Check("a way to another temperature", Tell("temperature", "to=10 in=2") && Said("to") == "10", told);
  run(1000);
  Near("half way after half of the time", Now().temperature, -10 + 20 * (rs_sim_time_ns(world) * 1e-9 - start) / 2, 0.3);
  run(1200);
  Near("there", Now().temperature, 10, 1e-6);
  Check("rain again", Now().weather.snow == 0 && Now().weather.rain > 2.9);

  Check("nonsense is refused with a reason", !Tell("temperature", "ground=warm") && std::strstr(told, "warm"), told);
  Check("so is what is not there", !Tell("temperature", "colour=3") && !Tell("temprature", ""), told);
  Check("and what is no temperature", !Tell("temperature", "ground=200"), told);
  Near("nothing changed", Now().temperature, 10, 1e-6);

  {
    const std::string table = std::string(argv[3]) + "/climate_test.csv";
    std::ofstream(table) << "time,temperature\n0,-2\n1,4\n2,-2\n";
    Check("a measured table", Tell("temperature", ("record=" + table).c_str()), told);
    double low = 99, high = -99;
    for (int i = 0; i < 300; ++i) rs_step(world, 10), low = std::min(low, Now().temperature), high = std::max(high, Now().temperature);
    Near("its lowest", low, -2, 0.05), Near("its highest", high, 4, 0.05);
    Check("a missing one is refused", !Tell("temperature", "record=nothing_here"), told);
    Tell("temperature", "record=\"\" ground=10");
  }

  for (const Sky &s : Skies()) {
    if (!Tell("weather", (std::string("sky=") + s.name).c_str())) Check(s.name, false, told);
    Tell("weather", "");
    if (Said("sky") != s.name && s.weather.snow_cover <= 0) Check(s.name, false, told);
  }
  Tell("weather", "season=1.5 wet=0.5 snow_cover=0.25 sky=few_clouds"), Tell("weather", "");
  Check("words before the sky count as well", Said("sky") == "few_clouds" && Said("wet") == "0.5" && Said("snow_cover") == "0.25", told);
  Tell("weather", "season=0 sky=partly_cloudy");
  Near("partly cloudy", Now().weather.clouds, 0.45, 1e-9);
  Tell("weather", "sky=storm");
  rs_wind wind;
  rs_get_wind(world, &wind);
  Near("a storm brings wind", wind.speed, 11, 1e-9);
  Tell("weather", "sky=clear"), rs_get_wind(world, &wind);
  Near("that goes with it", wind.speed, 0, 1e-9);
  Tell("temperature", "ground=12"), Tell("weather", "sky=snow");
  Check("who asks for snow gets the cold", Now().temperature <= 0 && Now().weather.snow > 1.9, told);
  Tell("temperature", "ground=-8 lapse=9.8 humidity=0.3"), Tell("weather", "sky=rain");
  Check("rain at -8 degrees is snow", Now().weather.rain == 0 && Now().weather.snow > 3.9 && Said("falls") == "snow", told);
  Tell("temperature", "ground=-6 lapse=-6");
  Check("with warm air above it is freezing rain", Now().weather.snow == 0 && Now().weather.rain > 3.9 && (Tell("weather", ""), Said("falls") == "rain"), told);
  Tell("temperature", "ground=-8 lapse=9.8"), Now();
  Check("an unknown sky is refused and the known ones named", !Tell("weather", "sky=nice") && std::strstr(told, "partly_cloudy"));

  gz::msgs::StringMsg ask, reply;
  bool good = false;
  ask.set_data("ground=-9");
  Check("the service", node.Request("/world/climate/temperature/set", ask, 2000, reply, good) && good && reply.data().find("ground=-9") != std::string::npos, reply.data());
  rs_step(world, 1);

  Tell("temperature", "sun=yes hour=9 day=240");
  rs_step(world, 10);
  const rs_environment before = Now();
  const uint64_t version = rs_scene_version(world);
  run(5000);
  Check("the sun moves on without a new scene", Now().sun[2] < before.sun[2] - 0.03 && rs_scene_version(world) == version);

  const std::string saved = std::string(argv[3]) + "/climate_saved.sdf";
  Check("saved", rs_save(world, saved.c_str(), err, sizeof err) == 0, err);
  rs_close(world);
  config.world_file = saved.c_str();
  world = rs_open(&config, err, sizeof err);
  if (!world) return std::printf("FAIL %s\n", err), 1;
  rs_step(world, 1);
  Near("the saved world is as cold", Now().temperature, -9, 0.01);
  Near("with its lapse", Now().lapse, 9.8, 1e-9);
  Check("and it rains there, which is snow", Now().weather.snow > 3.9);
  rs_close(world);
  std::printf("%d failures\n", failures);
  return failures != 0;
}

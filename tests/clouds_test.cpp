// The clouds: which ones a weather, a month and an hour bring, that they go with the wind of their height, and that they are set,
// asked for and saved with words.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>

#include "../src/clouds.hpp"
#include "../src/words.hpp"
#include "robosim/core.h"

using namespace robosim;
static int failures = 0;
static void Check(const char *what, bool ok, const std::string &more = "") {
  std::printf("%s %s %s\n", ok ? "ok  " : "FAIL", what, more.c_str());
  failures += !ok;
}
static std::string Names(const std::vector<CloudLayer> &all) {
  std::string out;
  for (const auto &l : all) out += std::string(out.empty() ? "" : " ") + l.kind->name;
  return out;
}
static bool Has(const std::vector<CloudLayer> &all, const char *part) { return Names(all).find(part) != std::string::npos; }

int main(int argc, char **argv) {
  if (argc < 4) return 2;
  Check("24 kinds", CloudKinds().size() == 24);
  for (const auto &k : CloudKinds())
    if (!(k.base >= k.winter && k.thick > 0 && k.period > 0 && k.cover > 0 && k.cover <= 1 && (k.level == 2 ? k.depth > 0 : k.takes > 0))) Check(k.name, false, "has odd numbers");

  // Every weather at all times: they hide the share of the sky that it says, and never too many at once.
  bool share = true, few = true;
  for (const Sky &s : Skies())
    for (double month = 1; month < 13; month += 1)
      for (double hour = 0; hour < 24; hour += 3) {
        const auto all = CloudsFor(s.weather, {month, hour, 39});
        const auto high = std::count_if(all.begin(), all.end(), [](const CloudLayer &l) { return l.kind->level == 2; });
        few &= high <= 1 && static_cast<int>(all.size()) - high <= 3 && all.size() <= RS_MAX_CLOUDS;
        if (s.weather.rain + s.weather.snow <= 0) share &= std::fabs(CloudShare(all) - s.weather.clouds) < 0.011;
        else share &= CloudShare(all) >= s.weather.clouds - 0.011;
      }
  Check("the layers hide the share of the sky that the weather says", share);
  Check("no more layers than can be shown", few);
  const auto at = [](const char *sky, double month, double hour, double latitude = 39) { return CloudsFor(SkyNamed(sky).weather, {month, hour, latitude}); };
  Check("a clear sky is empty", at("clear", 7, 12).empty());
  Check("a summer afternoon has heaps", Has(at("partly_cloudy", 7, 15), "cumulus_mediocris"), Names(at("partly_cloudy", 7, 15)));
  Check("its morning has flat ones", Has(at("partly_cloudy", 7, 9), "cumulus_humilis"), Names(at("partly_cloudy", 7, 9)));
  Check("winter has flat ones", Has(at("partly_cloudy", 1, 15), "cumulus_humilis"), Names(at("partly_cloudy", 1, 15)));
  Check("south of the equator July is winter", Has(at("partly_cloudy", 7, 15, -35), "cumulus_humilis"));
  Check("rain falls out of a thick sheet", Has(at("rain", 4, 12), "nimbostratus"));
  Check("a storm has a thundercloud and its dark base", Has(at("storm", 7, 16), "cumulonimbus") && Has(at("storm", 7, 16), "nimbostratus"));
  Check("heavy rain in winter falls out of a sheet", !Has(at("heavy_rain", 1, 12), "cumulonimbus") && Has(at("heavy_rain", 1, 12), "nimbostratus"));
  bool rains = true, lower = true;
  for (double month = 1; month < 13; month += 1)
    for (double hour = 0; hour < 24; hour += 3)
      for (double wind = 0; wind < 25; wind += 4)
        for (const Sky &s : Skies()) {
          const auto all = CloudsFor(s.weather, {month, hour, 39}, wind);
          if (s.weather.rain + s.weather.snow >= 1) rains &= Has(all, "nimbostratus") || Has(all, "cumulonimbus") || Has(all, "congestus");
          if (s.weather.rain + s.weather.snow <= 0) share &= std::fabs(CloudShare(all) - s.weather.clouds) < 0.011;
          few &= std::count_if(all.begin(), all.end(), [](const CloudLayer &l) { return l.kind->level < 2; }) <= 3;
        }
  lower = at("storm", 1, 16)[0].thick < 0.8 * at("storm", 7, 16)[0].thick;
  Check("in every month, hour and wind rain has a cloud that rains", rains && share && few);
  Check("thunderclouds of winter are lower", lower);
  const auto windy = [](double wind) { return CloudsFor(SkyNamed("partly_cloudy").weather, {7, 14, 39}, wind); };
  Check("a fresh wind sets heaps in streets, a storm tears them", Has(windy(8), "radiatus") && Has(windy(16), "fractus") && !Has(windy(1), "radiatus"), Names(windy(8)) + " / " + Names(windy(16)));
  Check("a closed winter sky is low and grey", Has(at("overcast", 1, 12), "stratus"));
  const auto dry = CloudsFor(SkyNamed("few_clouds").weather, {7, 14, 39, true, 32, 0.3}), damp = CloudsFor(SkyNamed("few_clouds").weather, {7, 14, 39, true, 20, 0.75});
  Check("dry air lifts the base", dry[0].base > 2300 && damp[0].base < 700, std::to_string(dry[0].base) + " m and " + std::to_string(damp[0].base) + " m");

  rs_wind wind{};
  wind.speed = 6, wind.direction = 270, wind.height = 10, wind.roughness = 0.03;
  double low[2], high[2], lens[2];
  const auto layer = [](const char *name) { const auto &k = CloudNamed(name); return CloudLayer{&k, 0.5, k.base, k.thick}; };
  CloudWind(wind, layer("cumulus_humilis"), 39, low), CloudWind(wind, layer("cirrus_fibratus"), 39, high), CloudWind(wind, layer("altocumulus_lenticularis"), 39, lens);
  Check("a west wind carries them east", low[0] > 8 && low[0] < 20 && low[1] < 0, std::to_string(low[0]) + " " + std::to_string(low[1]));
  Check("it blows harder further up", std::hypot(high[0], high[1]) > 1.5 * std::hypot(low[0], low[1]));
  Check("lenses stand still behind their mountain", std::hypot(lens[0], lens[1]) == 0);

  double leans[2], calm[2];
  wind.speed = 15, CloudLean(wind, layer("cumulus_congestus"), 39, leans), wind.speed = 0, CloudLean(wind, layer("cumulus_congestus"), 39, calm), wind.speed = 6;
  Check("a strong west wind bends towers east", leans[0] > 0.2 && leans[0] <= 0.6 && std::hypot(calm[0], calm[1]) < 0.16);

  {  // Another wind while it runs: they take it on within a minute, change within minutes, and never jump.
    CloudClock c;
    const rs_weather w = SkyNamed("partly_cloudy").weather;
    rs_wind blows = wind;
    blows.speed = 1;
    c.Step(0, w, {7, 15, 39}, blows);
    rs_environment e{}, was{};
    c.Out(was);
    blows.speed = 9, blows.direction = 180;
    bool jumps = false;
    double way[2] = {0, 0};
    for (int i = 1; i <= 1200; ++i) {
      c.Step(i * 0.25, w, {7, 15 + i / 14400., 39}, blows);
      c.Out(e);
      for (int k = 0; k < e.cloud_count; ++k)
        for (int j = 0; j < was.cloud_count; ++j)
          if (!std::strcmp(e.clouds[k].kind, was.clouds[j].kind)) {
            for (int d = 0; d < 2; ++d) way[d] = (e.clouds[k].drift[d] - was.clouds[j].drift[d]) / 0.25;
            jumps |= std::hypot(way[0], way[1]) > 40 || std::fabs(e.clouds[k].cover - was.clouds[j].cover) > 0.01 || std::hypot(e.clouds[k].lean[0] - was.clouds[j].lean[0], e.clouds[k].lean[1] - was.clouds[j].lean[1]) > 0.02;
          }
      was = e;
    }
    Check("a south wind takes them north", !jumps && way[1] > 5 && std::fabs(way[0]) < way[1], std::to_string(way[0]) + " " + std::to_string(way[1]));
    Check("and sets them in streets", Has(c.Layers(), "cumulus_radiatus") && !Has(c.Layers(), "mediocris"), Names(c.Layers()));
  }
  {  // The clock alone.
    CloudClock c;
    const rs_weather w = SkyNamed("partly_cloudy").weather;
    c.Step(0, w, {7, 15, 39}, wind);
    c.Step(100, w, {7, 15, 39}, wind);
    rs_environment e{};
    c.Out(e);
    Check("they have come as far as the wind takes them", e.cloud_count > 0 && std::fabs(e.clouds[0].drift[0] - 100 * low[0]) < 1, std::to_string(e.clouds[0].drift[0]));
    // A day in steps of a minute: nothing jumps, and the evening has other clouds than the afternoon.
    std::string before = Names(c.Layers());
    bool jumps = false;
    auto last = c.Layers();
    for (int minute = 1; minute < 480; ++minute) {
      c.Step(100 + minute, w, {7, 15 + minute / 60., 39}, wind);
      for (const auto &l : c.Layers()) {
        const auto old = std::find_if(last.begin(), last.end(), [&](const CloudLayer &q) { return q.kind == l.kind; });
        jumps |= std::fabs(l.cover - (old == last.end() ? 0 : old->cover)) > 0.11;
      }
      last = c.Layers();
    }
    Check("the hour changes them slowly", !jumps && Names(c.Layers()) != before, before + " -> " + Names(c.Layers()));
    c.Step(0, w, {7, 15, 39}, wind);
    c.Out(e);
    Check("after a restart they are where they began", e.clouds[0].drift[0] == 0);
    const auto refused = [&](const char *words) { try { c.Set(words); return false; } catch (const std::exception &) { return true; } };
    Check("nonsense is refused", refused("cumulus_giganticus=1") && refused("stratus=2") && refused("stratus.colour=2") && refused("stratus=1 auto=yes") &&
                                     refused("stratus=.1 nimbostratus=.1 altocumulus=.1 altostratus=.1") && refused("cirrostratus=1 contrails=.1"));
  }

  {
    // Showers fall below their towers and nowhere else; the rain of a sheet falls everywhere.
    CloudClock c;
    rs_weather w{};
    w.rain = 6, w.clouds = 0.4;
    rs_wind wind{};
    wind.speed = 5, wind.direction = 270, wind.height = 10, wind.roughness = 0.03;
    const CloudTimes noon{7, 15, 39};
    c.Step(0, w, noon, wind);
    const auto wet = [&](double z) {
      int hit = 0;
      for (int x = 0; x < 64; ++x)
        for (int y = 0; y < 64; ++y) {
          const double p[3] = {x * 400., y * 400., z};
          hit += c.Falls().Share(p) > 0.1;
        }
      return hit / 4096.;
    };
    const double middle[3] = {0, 0, 0}, high[3] = {0, 0, c.Falls().base};
    Check("a sky with gaps rains below its towers", c.Falls().map && Has(c.Layers(), "congestus") && wet(0) > 0.03 && wet(0) < 0.25, std::to_string(wet(0)));
    Check("the first shower is over the middle of the world", c.Falls().Share(middle) > 0.8, std::to_string(c.Falls().Share(middle)));
    // The drops stay behind: what falls here now left the cloud when that was farther back.
    double moved[2] = {c.Falls().lag[0] * c.Falls().base, c.Falls().lag[1] * c.Falls().base};
    const double above[3] = {moved[0], moved[1], high[2]};
    Check("a drop falls behind its cloud", std::hypot(moved[0], moved[1]) > 20 && std::fabs(c.Falls().Share(above) - c.Falls().Share(middle)) < 1e-9, std::to_string(moved[0]));
    double way[2];
    CloudWind(wind, c.Layers()[0], 39, way);
    for (int i = 1; i <= 600; ++i) c.Step(i, w, noon, wind);
    const double on[3] = {600 * way[0], 600 * way[1], 0};
    Check("it goes with the wind", c.Falls().Share(on) > 0.8 && c.Falls().Share(middle) < 0.1, std::to_string(c.Falls().Share(on)) + " " + std::to_string(c.Falls().Share(middle)));
    rs_environment e{};
    c.Out(e);
    Check("the pictures are told which cloud it is", e.shower == 0 && !std::strcmp(e.clouds[0].kind, "cumulus_congestus") && e.shower_version > 0);
    // As the pictures look it up: Unreal's y runs the other way.
    double worst = 0;
    for (int i = 0; i < 200; ++i) {
      const double p[3] = {i * 137. - 9000, i * i * 1.7 - 20000, 0}, X = std::cos(-e.clouds[0].along), Y = std::sin(-e.clouds[0].along);
      const double lag = e.clouds[0].base, qx = p[0] + e.shower_lag[0] * lag - e.clouds[0].drift[0], qy = -(p[1] + e.shower_lag[1] * lag - e.clouds[0].drift[1]);
      const double u = (qx * X + qy * Y) / e.clouds[0].period * 64 - 0.5, v = (-qx * Y + qy * X) / e.clouds[0].period * 64 - 0.5;
      const auto cell = [](double a) { return ((static_cast<int>(std::floor(a)) % 64) + 64) % 64; };
      const auto &m = *c.Falls().map;
      const double a = u - std::floor(u), b = v - std::floor(v);
      const auto get = [&](int x, int y) { return m[(cell(v) + y) % 64 * 64 + (cell(u) + x) % 64] / 255.; };
      worst = std::max(worst, std::fabs((get(0, 0) * (1 - a) + get(1, 0) * a) * (1 - b) + (get(0, 1) * (1 - a) + get(1, 1) * a) * b - c.Falls().Share(p)));
    }
    Check("and find it at the same places", worst < 1e-6, std::to_string(worst));
    w.clouds = 1;
    c.Step(601, w, noon, wind);
    Check("out of a closed sheet it falls everywhere", !c.Falls().map && wet(0) == 1 && c.Falls().Share(middle) == 1);
    CloudClock storm;
    storm.Step(0, SkyNamed("storm").weather, noon, wind);
    double least = 1;
    for (int i = 0; i < 64; ++i) { const double p[3] = {i * 800., 0, 0}; least = std::min(least, storm.Falls().Share(p)); }
    Check("a storm is worst below its tower, and it rains beside it", storm.Falls().Share(middle) > 0.8 && least > 0.3 && least < 0.4, std::to_string(least));
  }
  {
    double january[3], may[3], august[3], cold[3], south[3];
    GrassOf(1.5, 40, 900, january), GrassOf(4.8, 40, 900, may), GrassOf(8.9, 37, 50, august), GrassOf(1.5, 5, 0, cold), GrassOf(7.5, -40, 900, south);
    Check("where summers have no rain the grass is dry from July to September, and green in spring and at the end of autumn", DrySummer(5, 38) == 0 && DrySummer(7.5, 38) == 1 && DrySummer(9, 38) == 1 && DrySummer(11.5, 38) == 0 && DrySummer(1.5, -38) == 1);
    const auto text = [](const double g[3]) { return std::to_string(g[0]) + " " + std::to_string(g[1]) + " " + std::to_string(g[2]); };
    Check("grass sleeps in winter", january[0] > 0.8 && january[1] == 0 && south[0] > 0.8, text(january));
    Check("is fresh in spring", may[2] > 0.4 && may[0] < 0.3, text(may));
    Check("and dry at the end of a hot summer", august[1] > 0.4 && august[0] == 0, text(august));
    Check("near the equator it knows no winter", cold[0] == 0, text(cold));
  }

  char told[8192];
  rs_config config{};
  config.abi_version = RS_ABI_VERSION, config.world_file = argv[1], config.server_config = argv[2];
  rs_world *world = rs_open(&config, told, sizeof told);
  if (!world) return std::printf("FAIL %s\n", told), 1;
  const auto tell = [&](const char *what, const char *words) {
    const bool ok = rs_tell(world, what, words, told, sizeof told) == 0;
    rs_step(world, 2);
    return ok;
  };
  rs_environment e;
  Check("clouds are set with words", tell("clouds", "altocumulus=0.5 altocumulus.base=4100 cirrus_uncinus=0.3"), told);
  rs_get_environment(world, &e);
  Check("they are there", e.cloud_count == 2 && !std::strcmp(e.clouds[0].kind, "altocumulus") && e.clouds[0].base == 4100 && e.clouds[1].level == 2);
  Check("the weather knows their share", std::fabs(e.weather.clouds - 0.5) < 1e-3);
  const std::string saved = std::string(argv[3]) + "/clouds_saved.sdf";
  Check("saved", rs_save(world, saved.c_str(), told, sizeof told) == 0);
  std::stringstream text;
  text << std::ifstream(saved).rdbuf();
  Check("the saved world has them", text.str().find("altocumulus.base") != std::string::npos);
  Check("another sky brings its own", tell("weather", "sky=storm") && tell("clouds", "") && std::strstr(told, "auto=yes") && std::strstr(told, " cumulonimbus="), told);
  // Who knows nothing of clouds: a season and a sky are enough.
  Check("the temperature follows the season again", tell("temperature", "usual=yes sun=yes"), told);
  Check("winter", tell("weather", "sky=partly_cloudy season=winter") && tell("temperature", ""), told);
  rs_get_environment(world, &e);
  const double january = e.temperature;
  Check("is cold, the sun is low", std::strstr(told, "usual=yes") && january < 10 && january > -10 && e.sun[2] > -0.6, std::to_string(january) + " " + std::to_string(e.sun[2]) + told);
  tell("weather", "season=summer"), tell("temperature", ""), rs_get_environment(world, &e);
  Check("summer is warm, the sun high, with other clouds", e.temperature > january + 12 && e.sun[2] < -0.8, std::string(told) + std::to_string(e.temperature) + " " + std::to_string(e.sun[2]));
  Check("a shower at noon", tell("weather", "sky=partly_cloudy") && tell("weather", "rain=6 clouds=0.4"), told);
  rs_get_environment(world, &e);
  uint8_t map[RS_SHOWER_SIDE * RS_SHOWER_SIDE];
  int without = 0, with = 0;
  double thick = 0, thin = 1;
  for (int i = 0; i < 64; ++i) {
    const double p[3] = {i * 400., 0, 0};
    rs_air air;
    rs_air_at(world, p, &air);
    without += air.rain < 0.1, with += air.rain > 4, thick = std::max(thick, air.extinction), thin = std::min(thin, air.extinction);
  }
  Check("it rains in some places and is dry in others", e.shower >= 0 && rs_shower_map(world, map) && without > 20 && with > 0 && thin == 0 && thick > 5e-4, std::to_string(without) + " " + std::to_string(with));
  {  // The ground is wet where the shower was, not elsewhere.
    uint8_t lies[RS_GROUND_SIDE * RS_GROUND_SIDE * 2];
    const auto most = [&] { int high = 0, low = 255; for (size_t i = 0; i < sizeof lies; i += 2) high = std::max<int>(high, lies[i]), low = std::min<int>(low, lies[i]); return std::pair(low, high); };
    Check("the pictures are told where it is wet", e.ground_version > 0 && rs_ground_map(world, lies) && most() == std::pair(0, 255), std::to_string(most().first) + " " + std::to_string(most().second));
    int fits = 0, all = 0;
    rs_air here, far;
    const double middle[3] = {0, 0, 0};
    rs_air_at(world, middle, &here);
    for (int i = 0; i < RS_GROUND_SIDE; i += 3) {
      const double p[3] = {(i - 63.5) * RS_GROUND_STEP, (i / 2 - 63.5) * RS_GROUND_STEP, 0};
      rs_air_at(world, p, &far);
      ++all, fits += std::fabs(far.wet - lies[(i / 2 * RS_GROUND_SIDE + i) * 2] / 255.0) < 0.01;
    }
    Check("who asks for a place gets the same", here.wet > 0.95 && here.snow_cover < 0.01 && fits == all, std::to_string(here.wet) + " " + std::to_string(fits));
    Check("when the rain is over the wet place stays where it is", tell("weather", "rain=0") && rs_ground_map(world, lies) && most().first == 0 && most().second > 240, std::to_string(most().second));
    tell("weather", "wet=1"), rs_get_environment(world, &e);
    Check("wet everywhere when somebody says so", e.ground_version == 0 && e.weather.wet > 0.99 && !rs_ground_map(world, lies), std::to_string(e.weather.wet));
  }
  Check("rain brings its cloud", tell("weather", "sky=clear") && tell("weather", "rain=4") && tell("clouds", "") && std::strstr(told, "nimbostratus="), told);
  Check("rain out of a clear sky is there for who asks, and it says so", tell("weather", "sky=clear") && tell("weather", "rain=4 clouds=0") && std::strstr(told, "unusual="), told);
  rs_get_environment(world, &e);
  Check("no clouds then", e.cloud_count == 0 && e.weather.rain > 3);
  Check("snow in summer says so, too", tell("weather", "sky=snow") && std::strstr(told, "snow in summer") && tell("weather", "sky=partly_cloudy") && !std::strstr(told, "unusual="), told);
  rs_tell(world, "weather", "sky=clear", told, sizeof told), rs_tell(world, "weather", "rain=4", told, sizeof told);
  Check("a second word before the next step goes on from the first", std::strstr(told, "visibility=0 ") && std::strstr(told, "clouds=1 "), told);
  rs_step(world, 2);
  tell("temperature", "ground=21"), tell("weather", "season=winter"), rs_get_environment(world, &e);
  Check("a temperature that was set stays", std::fabs(e.temperature - 21) < 0.5, std::to_string(e.temperature) + " " + std::to_string(e.sun[2]));
  rs_close(world);
  config.world_file = saved.c_str();
  world = rs_open(&config, told, sizeof told);
  if (!world) return std::printf("FAIL %s\n", told), 1;
  rs_step(world, 1);
  rs_get_environment(world, &e);
  Check("a world file holds clouds", e.cloud_count == 2 && std::fabs(e.weather.clouds - 0.5) < 1e-3);
  rs_close(world);
  std::printf("%d failures\n", failures);
  return failures != 0;
}

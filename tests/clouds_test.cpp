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
  Check("a storm has a thundercloud", Has(at("storm", 7, 16), "cumulonimbus"));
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

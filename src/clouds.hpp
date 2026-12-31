// Which clouds there are, how high, and how far the wind up there has carried them. The pictures are made elsewhere from rs_cloud_layer.
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "climate.hpp"
#include "robosim/core.h"

namespace robosim {

struct CloudKind {
  const char *name;
  int level;  // 0 low, 1 middle, 2 high and of ice
  double base, winter, thick, period, cover, takes, depth, wind;
  const char *about;
};
const std::vector<CloudKind> &CloudKinds();
/// Throws with all the names when there is none like it.
const CloudKind &CloudNamed(const std::string &name);

struct CloudLayer {
  const CloudKind *kind;
  double cover, base, thick;
};

/// What the choice depends on.
struct CloudTimes {
  double month = 7, hour = 12, latitude = 45;
  bool given = false;      // the two below are known
  double celsius = 15, humidity = 0.5;
};
/// The clouds that belong to this weather, this month, this hour and this wind (m/s near the ground). Together the low and middle ones cover weather.clouds of the sky.
std::vector<CloudLayer> CloudsFor(const rs_weather &weather, const CloudTimes &times, double wind = 0);
/// The share of the sky behind low and middle clouds that lie by chance above each other.
double CloudShare(const std::vector<CloudLayer> &layers);
/// How fast and where to a layer goes, m/s. Aloft it blows harder and turned to the right of the wind below (to the left south of the equator).
void CloudWind(const rs_wind &wind, const CloudLayer &layer, double latitude, double out[2]);
/// Metres that a cloud leans for each metre up, east and north. A usual wind bends the clouds of the files already; a calm sets them up a little.
void CloudLean(const rs_wind &wind, const CloudLayer &layer, double latitude, double out[2]);

/// Where it rains or snows when that comes out of single towers: below them, as hard as asked for in the middle, and little or nothing beside them.
struct Showers {
  static constexpr int kSide = 64;
  using Map = std::array<uint8_t, kSide * kSide>;
  std::shared_ptr<const Map> map;   // of one period of the clouds; none: it falls everywhere alike
  int layer = -1;                   // of rs_environment.clouds
  double period = 1, base = 0, along = 0, drift[2] = {0, 0};
  double lag[2] = {0, 0};           // metres that drops stay behind their cloud for each metre that they fell
  double beside = 0;                // out of the sheet around the towers
  double speed[2] = {0, 0};         // m/s, of the clouds
  uint32_t version = 0;             // of the map
  /// The share of what was asked for that falls here, 0 to 1.
  double Share(const double place[3]) const;
};

/// Holds what was asked for and moves it on.
class CloudClock {
 public:
  /// "cumulus_mediocris=0.4 cumulus_mediocris.base=1200 cirrus_uncinus=0.3 pattern=2" or "auto=yes". Throws, and leaves everything as it was.
  void Set(const std::string &words);
  void Auto() { given_.clear(), chosen_ = false; }
  bool Given() const { return !given_.empty(); }
  const std::vector<CloudLayer> &Layers() const { return now_; }
  double Share() const { return CloudShare(given_); }
  /// `time` seconds of the simulation; when it runs back, the clouds are where they began.
  void Step(double time, const rs_weather &weather, const CloudTimes &times, const rs_wind &wind);
  void Out(rs_environment &out) const;
  const Showers &Falls() const { return falls_; }
  /// As words for the world file; empty when chosen by the weather.
  std::vector<std::pair<std::string, std::string>> Values() const;
  std::string Tell();

 private:
  void Rain(const rs_weather &weather, const rs_wind &wind);
  Showers falls_;
  double falls_cover_ = -1;
  const CloudKind *falls_kind_ = nullptr;
  std::vector<CloudLayer> given_, now_;
  struct Way { double drift[2] = {0, 0}, along = 0, speed[2] = {0, 0}, lean[2] = {0, 0}; bool fresh = true; };
  std::vector<Way> ways_;
  rs_weather weather_{};
  CloudTimes times_;
  rs_wind wind_{};
  double time_ = 0, hour_ = 12, blown_ = 0;  // blown_: the wind that the clouds were chosen for
  bool turning_ = false;                     // a new wind is changing them
  int pattern_ = 0;
  bool chosen_ = false;
};

}  // namespace robosim

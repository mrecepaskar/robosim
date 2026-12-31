// The temperature over time as the user sets it, what falls and lies at it, and the states of the sky. The air itself is in air.hpp.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "air.hpp"
#include "robosim/core.h"

namespace robosim {

/// How much of what falls is snow at this temperature.
inline double SnowShare(double celsius) { return celsius <= 0 ? 1 : celsius >= 2 ? 0 : 1 - celsius / 2; }
/// The same at a height. What melts in warm air above, up to 1500 m, comes down as rain through the frost below: freezing rain.
inline double SnowShare(const ClimateNow &air, double z) {
  return std::min(SnowShare(air.Kelvin(z) - kZeroCelsius), SnowShare(air.Kelvin(z + 1500) - kZeroCelsius));
}

struct ClimateSettings {
  bool given = false;
  double ground = 15;      // Celsius at z = 0; the mean of the day when it swings
  double lapse = 6.5;      // degrees for each kilometre
  double swing = 0;        // the warmest hour is so much warmer than the mean, the coldest so much colder
  double warmest = 15;     // hour of the day
  double hour = 12;        // when the simulation begins
  double day = 86400;      // seconds of simulation from midnight to midnight
  double humidity = 0.5, pressure = 1013.25;  // hPa, brought to the level of the sea
  bool sun = false;        // the sun moves with the hour
  double month = 6;        // for the sun
  double latitude = NAN;   // for the sun, when not that of the world
  std::string record;      // a table of time (s) and temperature
  bool usual = false;      // nobody said how warm it is: it follows the season, the place and the sky
};

/// The temperature and humidity that are usual in this month (1 to 12.99), at this place (degrees north, metres above the sea), below this sky.
void MakeUsual(ClimateSettings &settings, double month, double latitude, double elevation, const rs_weather &sky);
/// What hardly occurs in nature together, in words; empty when all fits.
std::string Unusual(const rs_weather &weather, double month, double latitude, double celsius);

struct Showers;

/// What lies on the ground where, after showers.
struct Lying {
  static constexpr int kSide = RS_GROUND_SIDE;
  std::array<std::array<float, 2>, size_t{kSide} * kSide> places;  // wet and snow cover, 0 to 1; rows from south to north
  std::array<double, 2> At(double x, double y) const;
};

class ClimateClock {
 public:
  void Set(const ClimateSettings &settings, const std::string &world_folder);  // throws, and leaves everything as it was
  const ClimateSettings &Settings() const { return settings_; }
  void Go(double ground, double seconds);  // from now on, evenly
  void Restart(const rs_weather &weather);
  void SetPlace(double elevation, double latitude) { elevation_ = elevation, latitude_ = latitude; }
  /// `passed` seconds after the last call. Snow gathers and melts, rain wets and dries.
  const ClimateNow &Step(double time, double passed, const rs_weather &asked);
  const ClimateNow &Now() const { return now_; }
  double Hour() const { return hour_; }
  double Elevation() const { return elevation_; }
  double Latitude() const { return std::isnan(settings_.latitude) ? latitude_ : settings_.latitude; }
  /// What falls and lies at a height, given what the user has asked for.
  rs_weather At(double z, const rs_weather &asked) const;
  /// The weather was set: its ground counts from now on.
  void SetGround(const rs_weather &weather) { wet_ = weather.wet, cover_ = weather.snow_cover, set_ = true; }
  /// Somebody has said how wet or how white it is: everywhere, also below showers.
  void Everywhere(bool wet, bool cover) { all_[0] |= wet, all_[1] |= cover; }
  /// After Step and the clouds: what falls in showers wets their way only. The numbers of At are then those of the wettest and the whitest place.
  void Lie(double passed, const rs_weather &asked, const Showers &falls);
  const std::shared_ptr<const Lying> &Ground() const { return lying_; }
  uint32_t GroundVersion() const { return lying_ ? version_ : 0; }
  /// Along which way the sun shines at this hour: x east, y north, z up.
  void SunWay(double out[3]) const;
  std::string Tell() const;  // the settings as words

 private:
  double Celsius(double time) const;  // on the ground
  ClimateSettings settings_;
  ClimateNow now_;
  double elevation_ = 0, latitude_ = 45, time_ = 0, hour_ = 12;
  void Fall(double hours, double rain, double snow, double &wet, double &cover) const;
  double wet_ = 0, cover_ = 0;
  bool set_ = false, all_[2] = {};         // SetGround and Everywhere came after the last Lie
  double was_[2] = {0, 0}, waits_ = 0;     // wet_ and cover_ then, seconds that Lie has not counted yet
  std::shared_ptr<const Lying> lying_;     // none: alike everywhere
  uint32_t version_ = 0;
  struct { bool on = false; double period = 0, drift[2] = {0, 0}; } before_;  // the showers at the last Lie
  struct { bool on = false; double from = 0, to = 0, start = 0, length = 1; } way_;
  std::vector<std::pair<double, double>> table_;
};

/// How much of the grass is asleep in winter, dry in summer and fresh in spring (0 to 1 each), by the mean temperatures that the month usually has there.
void GrassOf(double month, double latitude, double elevation, double out[3]);
/// How dry grass is that waits for the rain of autumn, 0 to 1: where summers have no rain, as in Anatolia.
double DrySummer(double month, double latitude);

/// The states of the sky by name: "clear", "partly_cloudy", "fog", "snow" ...
struct Sky {
  const char *name, *about;
  rs_weather weather;
};
const std::vector<Sky> &Skies();
/// Throws with all the names when there is none like it.
const Sky &SkyNamed(const std::string &name);
/// The name of the state that is nearest to this weather.
/// "autumn", or a month with its share such as "10.5".
double SeasonNamed(const std::string &text);
const char *NameOfSky(const rs_weather &weather);

}  // namespace robosim

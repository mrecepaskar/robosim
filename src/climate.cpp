#include "climate.hpp"

#include <algorithm>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include "clouds.hpp"
#include "wind_clock.hpp"
#include "words.hpp"

namespace robosim {

namespace {
std::vector<std::pair<double, double>> ReadTable(const std::string &path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("temperature: cannot read " + path);
  std::vector<std::pair<double, double>> out;
  std::string line;
  for (int n = 1; std::getline(file, line); ++n) {
    if (line.empty() || line[0] == '#' || line == "\r") continue;
    std::replace(line.begin(), line.end(), ',', ' '), std::replace(line.begin(), line.end(), ';', ' ');
    std::istringstream in(line);
    double t, c;
    if (!(in >> t >> c)) {
      if (out.empty()) continue;  // the names of the columns
      throw std::runtime_error("temperature: line " + std::to_string(n) + " of " + path + " is not TIME,TEMPERATURE");
    }
    if (!out.empty() && t <= out.back().first) throw std::runtime_error("temperature: the times in " + path + " do not grow at line " + std::to_string(n));
    if (c < -90 || c > 60) throw std::runtime_error("temperature: line " + std::to_string(n) + " of " + path + " is not in degrees Celsius");
    out.emplace_back(t, c);
  }
  if (out.size() < 2) throw std::runtime_error("temperature: " + path + " has fewer than two lines");
  for (auto &p : out) p.first -= out.front().first;
  return out;
}
}  // namespace

void ClimateClock::Set(const ClimateSettings &s, const std::string &world_folder) {
  if (s.record != settings_.record || table_.empty()) {
    std::vector<std::pair<double, double>> table;
    if (!s.record.empty()) table = ReadTable(FindWindRecord(s.record, world_folder));
    table_ = std::move(table);
  }
  settings_ = s;
  way_.on = false;
}

void ClimateClock::Go(double ground, double seconds) {
  const double from = settings_.given ? Celsius(time_) : now_.ground - kZeroCelsius;
  settings_.given = true, settings_.record.clear(), table_.clear(), settings_.swing = 0;
  settings_.ground = ground;
  way_ = {seconds > 0, from, ground, time_, std::max(seconds, 1e-9)};
}

void ClimateClock::Restart(const rs_weather &weather) {
  way_.on = false, time_ = 0;
  lying_ = nullptr, before_ = {}, was_[0] = was_[1] = waits_ = 0;
  SetGround(weather);
}

double ClimateClock::Celsius(double time) const {
  if (way_.on) return way_.from + (way_.to - way_.from) * std::clamp((time - way_.start) / way_.length, 0.0, 1.0);
  if (table_.size() > 1) {
    // The end leads back to the start within one more step of the table.
    const double step = table_.back().first / static_cast<double>(table_.size() - 1), t = std::fmod(time, table_.back().first + step);
    const auto next = std::upper_bound(table_.begin(), table_.end(), t, [](double a, const auto &p) { return a < p.first; });
    const auto &a = *(next - 1);
    const std::pair<double, double> b = next == table_.end() ? std::make_pair(table_.back().first + step, table_.front().second) : *next;
    return a.second + (b.second - a.second) * (t - a.first) / (b.first - a.first);
  }
  return settings_.ground + settings_.swing * std::cos(2 * M_PI * (settings_.hour + 24 * time / settings_.day - settings_.warmest) / 24);
}

const ClimateNow &ClimateClock::Step(double time, double passed, const rs_weather &asked) {
  time_ = time;
  hour_ = std::fmod(settings_.hour + 24 * time / settings_.day, 24.0);
  const ClimateNow standard = ClimateNow::Standard(elevation_);
  now_ = standard;
  now_.given = settings_.given;
  now_.humidity = settings_.humidity;
  if (settings_.given) {
    now_.ground = Celsius(time) + kZeroCelsius, now_.lapse = settings_.lapse / 1000;
    now_.pressure = standard.pressure * settings_.pressure / 1013.25;
    // Hours of weather; a day that takes a minute brings its snow as fast.
    const rs_weather falls = At(0, asked);
    if (!lying_) Fall(passed / 3600 * 86400 / settings_.day, falls.rain, falls.snow, wet_, cover_);
  } else {
    // Nobody asked: snow comes with frost.
    if (asked.snow > 0 && asked.rain <= 0) now_.ground = std::min(now_.ground, kZeroCelsius - 3);
    wet_ = asked.wet, cover_ = asked.snow_cover;
  }
  return now_;
}

void ClimateClock::Fall(double hours, double rain, double snow, double &wet, double &cover) const {
  const double warm = now_.ground - kZeroCelsius;
  // A centimetre of fresh snow, a millimetre of water, makes the ground white. Each degree melts 4 mm in a day, and rain
  // brings its warmth along.
  cover = std::clamp(cover + hours * (snow / 1.0 - std::max(warm, 0.0) * (4.0 / 24 + rain / 80)), 0.0, 1.0);
  // 0.2 mm of water wet it; the air takes 0.1 mm in an hour at 15 degrees, more when it is warm and dry.
  const double dries = 0.1 * std::exp(0.06 * (warm - 15)) * 2 * (1 - settings_.humidity);
  const double melts = cover > 0 && warm > 0 ? warm * 4 / 24 : 0;
  wet = std::clamp(wet + hours * (rain + melts - (rain > 0 ? 0 : dries)) / 0.2, 0.0, 1.0);
}

std::array<double, 2> Lying::At(double x, double y) const {
  const auto split = [](double metres, int &low) {
    const double at = std::clamp(metres / RS_GROUND_STEP + (kSide - 1) / 2.0, 0.0, kSide - 1.0);
    low = std::min(static_cast<int>(at), kSide - 2);
    return at - low;
  };
  int c, r;
  const double f = split(x, c), g = split(y, r);
  std::array<double, 2> out;
  for (int k = 0; k < 2; ++k) {
    const auto of = [&](int row, int column) { return static_cast<double>(places[static_cast<size_t>(row) * kSide + column][k]); };
    out[k] = (of(r, c) * (1 - f) + of(r, c + 1) * f) * (1 - g) + (of(r + 1, c) * (1 - f) + of(r + 1, c + 1) * f) * g;
  }
  return out;
}

void ClimateClock::Lie(double passed, const rs_weather &asked, const Showers &falls) {
  const rs_weather now = At(0, asked);
  const bool showers = falls.map != nullptr;
  const bool set = std::exchange(set_, false), all[2] = {set && std::exchange(all_[0], false), set && std::exchange(all_[1], false)};
  std::shared_ptr<Lying> next;
  const auto fill = [&](int k, double value) {
    if (!next) next = lying_ ? std::make_shared<Lying>(*lying_) : std::make_shared<Lying>();
    for (auto &place : next->places) place[k] = static_cast<float>(value);
  };
  // Without a temperature the user says how wet and how white it is at most, and snow stays.
  const double most[2] = {settings_.given ? 1 : asked.wet, settings_.given ? 1 : asked.snow_cover};
  const auto fall = [&](double hours, const Showers &from) {
    for (int r = 0; r < Lying::kSide; ++r)
      for (int c = 0; c < Lying::kSide; ++c) {
        const double at[3] = {(c - (Lying::kSide - 1) / 2.0) * RS_GROUND_STEP, (r - (Lying::kSide - 1) / 2.0) * RS_GROUND_STEP, 0};
        auto &place = next->places[static_cast<size_t>(r) * Lying::kSide + c];
        const double share = from.Share(at), rain = now.rain * share < 0.05 ? 0 : now.rain * share;
        double wet = place[0], cover = place[1];
        Fall(hours, rain, now.snow * share, wet, cover);
        if (!settings_.given) cover = std::max<double>(cover, place[1]);
        place = {static_cast<float>(std::min(wet, most[0])), static_cast<float>(std::min(cover, most[1]))};
      }
  };
  // Wet that comes with a shower is that of its way; anything else that was set counts everywhere.
  const bool wets = showers && now.rain > 0 && wet_ > was_[0] && !all[0];
  if (lying_ && set) {
    if (all[0] || (!wets && std::fabs(wet_ - was_[0]) > 0.01)) fill(0, wet_);
    if (all[1] || std::fabs(cover_ - was_[1]) > 0.01) fill(1, cover_);
  }
  // Other showers than a moment ago: the first ones, or somebody has put them elsewhere.
  const bool others = showers && (!before_.on || before_.period != falls.period || std::hypot(falls.drift[0] - before_.drift[0], falls.drift[1] - before_.drift[1]) > 1000 + 100 * passed);
  before_ = {showers, falls.period, {falls.drift[0], falls.drift[1]}};
  if (!lying_ && showers) fill(0, set && wets ? was_[0] : wet_), fill(1, cover_);
  if (others) {
    if (!next) next = std::make_shared<Lying>(*lying_);
    // It did not begin here: the clouds have come along for a while.
    const Lying lay = *next;
    waits_ = 0;
    for (int minute = 20; minute > 0; --minute) {
      Showers before = falls;
      for (int k = 0; k < 2; ++k) before.drift[k] -= falls.speed[k] * 60 * minute;
      fall(1 / 60.0, before);
    }
    // Those minutes are over: what lay here before has not dried in them.
    for (size_t i = 0; i < lay.places.size(); ++i)
      for (int k = 0; k < 2; ++k) next->places[i][k] = std::max(next->places[i][k], lay.places[i][k]);
  } else if (lying_) {
    waits_ += passed;
    const double hours = waits_ / 3600 * 86400 / settings_.day;
    if (waits_ >= 2 || (waits_ >= 0.25 && hours > 0.01)) {
      waits_ = 0;
      if (settings_.given || now.rain + now.snow > 0) {
        if (!next) next = std::make_shared<Lying>(*lying_);
        fall(hours, falls);
      }
    }
  }
  if (next) {
    lying_ = next, ++version_;
    if (!version_) ++version_;
  }
  if (lying_ && (next || set)) {
    float low[2] = {1, 1}, high[2] = {0, 0};
    for (const auto &place : lying_->places)
      for (int k = 0; k < 2; ++k) low[k] = std::min(low[k], place[k]), high[k] = std::max(high[k], place[k]);
    if (settings_.given) wet_ = high[0], cover_ = high[1];
    if (!showers && high[0] - low[0] < 0.02 && high[1] - low[1] < 0.02 && std::fabs(wet_ - high[0]) < 0.03 && std::fabs(cover_ - high[1]) < 0.03) lying_ = nullptr;
  }
  was_[0] = wet_, was_[1] = cover_;
}

rs_weather ClimateClock::At(double z, const rs_weather &asked) const {
  rs_weather out = asked;
  if (!(out.season > 0) && settings_.given) out.season = settings_.month + 0.5;
  if (!settings_.given) return out;
  const double all = asked.rain + asked.snow, share = SnowShare(now_, z);
  out.rain = all * (1 - share), out.snow = all * share;
  out.wet = wet_, out.snow_cover = cover_;
  return out;
}

void ClimateClock::SunWay(double out[3]) const {
  const double rad = M_PI / 180, day = (settings_.month - 0.5) * 30.4;
  const double tilt = -23.44 * rad * std::cos(2 * M_PI * (day + 10) / 365.24), at = Latitude() * rad, turned = (hour_ - 12) * 15 * rad;
  // Towards the sun: east, north, up.
  const double e = -std::cos(tilt) * std::sin(turned), n = std::cos(at) * std::sin(tilt) - std::sin(at) * std::cos(tilt) * std::cos(turned);
  const double u = std::sin(at) * std::sin(tilt) + std::cos(at) * std::cos(tilt) * std::cos(turned);
  out[0] = -e, out[1] = -n, out[2] = -u;
}

std::string ClimateClock::Tell() const {
  std::ostringstream out;
  out << "now=" << std::round((now_.ground - kZeroCelsius) * 100) / 100 << " ground=" << settings_.ground << " lapse=" << settings_.lapse << " swing=" << settings_.swing
      << " warmest=" << settings_.warmest << " hour=" << std::round(hour_ * 100) / 100 << " day=" << settings_.day << " humidity=" << settings_.humidity
      << " pressure=" << settings_.pressure << " sun=" << (settings_.sun ? "yes" : "no") << " month=" << settings_.month << " usual=" << (settings_.usual ? "yes" : "no") << " given=" << (settings_.given ? "yes" : "no")
      << (std::isnan(settings_.latitude) ? "" : " latitude=" + std::to_string(settings_.latitude)) << " record=" << Quoted(settings_.record);
  if (way_.on && time_ < way_.start + way_.length) out << " to=" << way_.to << " in=" << std::round(way_.start + way_.length - time_);
  return out.str();
}

void MakeUsual(ClimateSettings &s, double month, double latitude, double elevation, const rs_weather &w) {
  const double far = std::min(std::fabs(latitude), 75.0), summer = 0.5 + 0.5 * std::cos(2 * M_PI * (month - 7.7 + (latitude < 0 ? 6 : 0)) / 12);
  const double shut = std::clamp(w.clouds, 0.0, 1.0), falls = w.rain + w.snow;
  // Means over land: 16 degrees in the year at 40 degrees north, 11 more in July and 11 less in January; clouds keep the sun off in summer and the warmth in in winter.
  double warm = 27 - 0.007 * far * far + 0.28 * far * (2 * summer - 1) - 6.5 * elevation / 1000 + shut * shut * (summer > 0.5 ? -12 * (summer - 0.5) : 4 * (0.5 - summer));
  double swing = 6.5 - 5 * shut * shut;
  if (w.snow > 0) warm = std::min(warm, -2.0), swing = 0;
  else if (w.snow_cover > 0.5) warm = std::min(warm, -3.0), swing = 2;
  if (!s.given) s.sun = true;
  s.given = s.usual = true, s.record.clear(), s.month = std::floor(month);
  s.ground = std::round(warm * 10) / 10, s.swing = std::round(swing * 10) / 10;
  // Between showers the air is not that of the rain, or their clouds would hang down to the ground.
  s.humidity = falls > 0 && w.clouds >= 0.95 ? 0.93 : w.visibility > 0 && w.visibility < 3000 ? 0.98 : std::round((0.72 - 0.27 * summer + 0.15 * shut) * 100) / 100;
}

void GrassOf(double month, double latitude, double elevation, double out[3]) {
  const auto mean = [&](double when) {
    ClimateSettings s;
    MakeUsual(s, when, latitude, elevation, rs_weather{});
    return s.ground;
  };
  const auto smooth = [](double from, double to, double v) { const double x = std::clamp((v - from) / (to - from), 0.0, 1.0); return x * x * (3 - 2 * x); };
  // Grass grows above some 5 to 6 degrees. It pales and wakes two or three weeks later than the air cools and warms.
  const double late = mean(month - 0.6), now = mean(month), rises = now - late;
  out[0] = smooth(9, 1, late);
  // Weeks above 25 degrees dry what nobody waters; that shows most at the end of summer.
  out[1] = smooth(23.5, 27.5, mean(month - 1));
  out[2] = (1 - out[0]) * smooth(0.6, 2, rises) * smooth(20, 12, now);
}

double DrySummer(double month, double latitude) {
  if (latitude < 0) month = std::fmod(month + 5, 12) + 1;
  const auto ramp = [](double from, double to, double v) { const double x = std::clamp((v - from) / (to - from), 0.0, 1.0); return x * x * (3 - 2 * x); };
  return ramp(5.7, 7.2, month) * ramp(11.2, 10, month);
}

std::string Unusual(const rs_weather &w, double month, double latitude, double celsius) {
  const double falls = w.rain + w.snow, summer = 0.5 + 0.5 * std::cos(2 * M_PI * (month - 7.7 + (latitude < 0 ? 6 : 0)) / 12);
  std::string out;
  const auto add = [&](const char *what) { out += (out.empty() ? "" : "; ") + std::string(what); };
  if (falls > 0 && w.clouds < 0.3) add("it rains or snows out of an almost clear sky");
  if ((w.snow > 0 || w.snow_cover > 0.5) && summer > 0.6 && std::fabs(latitude) > 25 && std::fabs(latitude) < 65) add("snow in summer");
  if (w.snow > 0 && std::fabs(latitude) < 20) add("snow in the tropics");
  if (w.rain > 0 && w.snow <= 0 && celsius < -1) add("rain in the frost, which falls as snow");
  if (w.visibility > 0 && w.visibility < 1000 && w.clouds < 0.5 && falls <= 0 && celsius > 25) add("fog in the heat");
  return out;
}

const std::vector<Sky> &Skies() {
  // Visibility, rain, clouds, wet, snow, snow cover. The amounts are the middle of what weather services call by these names.
  static const std::vector<Sky> skies = {
      {"clear", "not a cloud", {0, 0, 0, 0, 0, 0}},
      {"few_clouds", "a few white clouds", {0, 0, 0.25, 0, 0, 0}},
      {"partly_cloudy", "sun and clouds in turns", {0, 0, 0.45, 0, 0, 0}},
      {"mostly_cloudy", "more clouds than sky", {0, 0, 0.7, 0, 0, 0}},
      {"overcast", "a closed grey sky, no shadows", {0, 0, 1, 0, 0, 0}},
      {"haze", "dry and pale, 5 km of sight", {5000, 0, 0.15, 0, 0, 0}},
      {"mist", "1.5 km of sight", {1500, 0, 0.8, 0.1, 0, 0}},
      {"fog", "200 m of sight", {200, 0, 1, 0.3, 0, 0}},
      {"dense_fog", "50 m of sight", {50, 0, 1, 0.4, 0, 0}},
      {"drizzle", "0.5 mm an hour", {6000, 0.5, 1, 0.6, 0, 0}},
      {"rain", "4 mm an hour", {0, 4, 1, 1, 0, 0}},
      {"heavy_rain", "20 mm an hour", {0, 20, 1, 1, 0, 0}},
      {"storm", "40 mm an hour, dark, with gusts and thunder", {4000, 40, 1, 1, 0, 0}},
      {"light_snow", "0.7 mm of water an hour", {0, 0, 1, 0, 0.7, 0.5}},
      {"snow", "2 mm of water an hour, white ground", {0, 0, 1, 0, 2, 1}},
      {"blizzard", "5 mm of water an hour, blown by a storm", {400, 0, 1, 0, 5, 1}},
      {"after_snow", "a clear sky over white ground", {0, 0, 0.1, 0, 0, 1}},
  };
  return skies;
}

const Sky &SkyNamed(const std::string &name) {
  std::string names;
  for (const Sky &s : Skies()) {
    if (name == s.name) return s;
    names += (names.empty() ? "" : ", ") + std::string(s.name);
  }
  throw std::runtime_error("there is no sky \"" + name + "\"; there are " + names);
}

double SeasonNamed(const std::string &text) {
  constexpr std::pair<const char *, double> kNames[] = {{"spring", 4.75}, {"summer", 7}, {"autumn", 10.7}, {"winter", 1.5}};
  for (const auto &[name, month] : kNames)
    if (text == name) return month;
  size_t read = 0;
  double month = -1;
  try {
    month = std::stod(text, &read);
  } catch (const std::exception &) {
  }
  if (read != text.size() || !(month == 0 || (month >= 1 && month < 13))) throw std::runtime_error("season: spring, summer, autumn, winter, or a month from 1 to 12.99, not " + text);
  return month;
}

const char *NameOfSky(const rs_weather &w) {
  const auto far = [](double a, double b, double unit) { return std::fabs(std::log((a + unit) / (b + unit))); };
  const Sky *best = nullptr;
  double least = 1e9;
  for (const Sky &s : Skies()) {
    const auto extinct = [](double visibility) { return visibility > 0 ? 3912 / visibility : 0; };  // per kilometre
    const double d = far(extinct(w.visibility), extinct(s.weather.visibility), 0.5) + 1.5 * far(w.rain, s.weather.rain, 0.2) + 1.5 * far(w.snow, s.weather.snow, 0.2) +
                     2 * std::fabs(w.clouds - s.weather.clouds) + 0.5 * std::fabs(w.snow_cover - s.weather.snow_cover) + 0.1 * std::fabs(w.wet - s.weather.wet);
    if (d < least) least = d, best = &s;
  }
  return best->name;
}

}  // namespace robosim

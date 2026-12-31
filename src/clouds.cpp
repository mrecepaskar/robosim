#include "clouds.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <sstream>
#include <stdexcept>

#include "wind.hpp"
#include "words.hpp"

namespace robosim {

const std::vector<CloudKind> &CloudKinds() {
  static const std::vector<CloudKind> kinds = {
#include "cloud_kinds.inc"
  };
  return kinds;
}

const CloudKind &CloudNamed(const std::string &name) {
  std::string names;
  for (const CloudKind &k : CloudKinds()) {
    if (name == k.name) return k;
    names += (names.empty() ? "" : ", ") + std::string(k.name);
  }
  throw std::runtime_error("there is no cloud \"" + name + "\"; there are " + names);
}

double CloudShare(const std::vector<CloudLayer> &layers) {
  double open = 1;
  for (const CloudLayer &l : layers)
    if (l.kind->level < 2) open *= 1 - l.cover;
  return 1 - open;
}

namespace {
struct RainOf { const char *kind, *order, *rain; };
constexpr RainOf kRain[] = {
#include "cloud_rain.inc"
};

/// How hard it rains below each place of the map of these clouds when they cover this share of the sky. Nothing for clouds that bring no showers.
std::shared_ptr<const Showers::Map> RainMap(const CloudKind &kind, double cover) {
  const auto digit = [](char c) { return c <= '9' ? c - '0' : c - 'a' + 10; };
  const auto number = [&](const char *t, size_t i) { return digit(t[2 * i]) * 16 + digit(t[2 * i + 1]); };
  for (const RainOf &r : kRain) {
    if (std::strcmp(r.kind, kind.name)) continue;
    auto out = std::make_shared<Showers::Map>();
    for (size_t i = 0; i < out->size(); ++i) {
      const double late = number(r.order, i) / 255.0 - cover;
      (*out)[i] = static_cast<uint8_t>(std::lround(number(r.rain, i) * std::clamp(1 - late / 0.1, 0.0, 1.0)));
    }
    return out;
  }
  return nullptr;
}

/// Metres over the ground to metres of the file: its rows run to the south when it lies along x, as Unreal draws them.
void ToMap(double along, const double from[2], double out[2]) {
  const double c = std::cos(along), s = std::sin(along);
  out[0] = from[0] * c + from[1] * s, out[1] = from[0] * s - from[1] * c;
}

/// 1 in the middle of summer, 0 in the middle of winter, by the hemisphere.
double Summer(const CloudTimes &t) { return 0.5 + 0.5 * std::cos(2 * M_PI * (t.month - 7.5 + (t.latitude < 0 ? 6 : 0)) / 12); }

/// Metres up to where rising air makes a cloud: 125 for each degree between the temperature and the dew point (Espy).
double Rises(const CloudTimes &t, const CloudKind &k) {
  const double s = Summer(t), usual = k.base * s + k.winter * (1 - s);
  if (!t.given) return usual;
  const double g = std::log(std::clamp(t.humidity, 0.05, 1.0)) + 17.62 * t.celsius / (243.12 + t.celsius), dew = 243.12 * g / (17.62 - g);
  return std::clamp(125 * (t.celsius - dew), 300.0, 3500.0);
}
}  // namespace

std::vector<CloudLayer> CloudsFor(const rs_weather &w, const CloudTimes &t, double wind) {
  std::vector<CloudLayer> out;
  const double summer = Summer(t), share = std::clamp(w.clouds, 0.0, 1.0);
  const auto add = [&](const char *name, double cover) -> CloudLayer & {
    const CloudKind &k = CloudNamed(name);
    const bool rising = std::strncmp(name, "cumul", 5) == 0 && std::strcmp(name, "cumulus_fractus") != 0;
    out.push_back({&k, cover, rising ? Rises(t, k) : k.base * summer + k.winter * (1 - summer), k.thick});
    // Towers end where the stratosphere begins, and in winter that is much lower.
    if (k.thick > 4000) out.back().thick *= 0.65 + 0.35 * summer;
    return out.back();
  };
  // Two layers that hide `share` of the sky together, when the first hides `first` of it.
  const auto rest = [&](double first) { return first >= 1 ? 0 : std::clamp(1 - (1 - share) / (1 - first), 0.0, 1.0); };
  const double falls = w.rain + w.snow;
  const bool day = t.hour > 7 && t.hour < 20;
  if (share <= 0) return out;
  if (w.rain >= 15) {
    // A thunderstorm: its tower, and around it the dark flat base that comes before the rain. The heavy rain of winter falls out of sheets.
    if (summer < 0.25 && w.rain < 30) {
      add("nimbostratus", share);
    } else {
      const double base = add("cumulonimbus", share * 0.5).base;
      add("nimbostratus", rest(share * 0.5)).base = base;
    }
    add("cumulus_fractus", 0.3);
  } else if (falls >= 1) {
    // Showers of a summer afternoon come out of towers, the rain of all other days out of a sheet.
    if (share < 0.95) add("cumulus_congestus", share);
    else add("nimbostratus", share), add("cumulus_fractus", 0.3);
  } else if (falls > 0) {
    add(w.snow > 0 ? "nimbostratus" : "stratus", share);
  } else if (w.visibility > 0 && w.visibility < 3000 && share > 0.5) {
    add("stratus", share).base = 150;
  } else if (share >= 0.9) {
    if (summer < 0.35) add("stratus", share).base = wind > 8 ? 600 : 450;  // the wind stirs it and lifts it
    else add("stratocumulus", 0.85), add("altostratus", rest(0.85));
  } else if (share >= 0.6) {
    const bool heaps = summer > 0.4 && t.hour > 10 && t.hour < 18;
    const double first = share * 0.75;
    add(heaps ? "cumulus_mediocris" : wind > 7 ? "stratocumulus_undulatus" : "stratocumulus", first), add("altocumulus", rest(first));
  } else {
    // The sun lifts the heaps: flat before noon, highest in the afternoon, sinking in the evening. In winter they stay flat.
    const double lift = summer * std::clamp(std::sin(M_PI * (t.hour - 8) / 12), 0.0, 1.0);
    // A fresh wind sets them in streets, a strong one tears them.
    const double torn = day ? std::clamp((wind - 9) / 6, 0.0, 1.0) * 0.6 * share : 0;
    add(!day ? "stratocumulus" : wind > 5 && wind <= 14 && share > 0.1 ? "cumulus_radiatus" : lift > 0.45 && share > 0.2 ? "cumulus_mediocris" : "cumulus_humilis", rest(torn));
    if (torn > 0.02) add("cumulus_fractus", torn).base = std::max(out[0].base - 200, 300.0);
    if (share > 0.15) add(summer > 0.5 ? "cirrus_fibratus" : "cirrus_uncinus", 0.35);
  }
  out.erase(std::remove_if(out.begin(), out.end(), [](const CloudLayer &l) { return l.cover < 0.01; }), out.end());
  return out;
}

void CloudWind(const rs_wind &wind, const CloudLayer &layer, double latitude, double out[2]) {
  // The logarithmic law ends near 300 m. Above, the wind grows on, and even over a calm ground it blows up there: usual means of the middle latitudes.
  const double top = wind.speed * WindProfile(300, wind.height, wind.roughness);
  constexpr double kCalm[] = {2, 7, 16}, kMore[] = {1, 1.3, 1.6}, kTurn[] = {20, 30, 35};
  const int level = layer.kind->level;
  const double speed = (kCalm[level] + kMore[level] * top) * layer.kind->wind;
  // From where it blows, like a compass; so it goes to the other side.
  const double from = (wind.direction + (latitude < 0 ? -1 : 1) * kTurn[level]) * M_PI / 180;
  out[0] = -std::sin(from) * speed, out[1] = -std::cos(from) * speed;
}

void CloudLean(const rs_wind &wind, const CloudLayer &layer, double latitude, double out[2]) {
  double v[2];
  CloudWind(wind, layer, latitude, v);
  const double speed = std::hypot(v[0], v[1]);
  // The files were computed in a wind that carries clouds at about 8 m/s. Low clouds only: thin sheets have no height to lean, and ice is drawn flat.
  const double lean = layer.kind->level == 0 && speed > 0.1 ? std::clamp(0.025 * (speed - 8), -0.15, 0.6) : 0;
  for (int k = 0; k < 2; ++k) out[k] = lean == 0 ? 0 : v[k] / speed * lean;
}

void CloudClock::Set(const std::string &words) {
  std::vector<CloudLayer> layers;
  int pattern = pattern_;
  bool automatic = false, other = false;
  for (const Word &w : Words(words)) {
    if (w.key == "auto") { automatic = w.Yes(); continue; }
    if (w.key == "pattern") { pattern = static_cast<int>(w.Number(0, 1e6)); continue; }
    other = true;
    const size_t dot = w.key.find('.');
    const CloudKind &kind = CloudNamed(w.key.substr(0, dot));
    auto at = std::find_if(layers.begin(), layers.end(), [&](const CloudLayer &l) { return l.kind == &kind; });
    if (at == layers.end()) layers.push_back({&kind, kind.cover, (kind.base + kind.winter) / 2, kind.thick}), at = layers.end() - 1;
    const std::string what = dot == std::string::npos ? "" : w.key.substr(dot + 1);
    if (what.empty()) { if (!w.text.empty()) at->cover = w.Number(0, 1); }
    else if (what == "base") at->base = w.Number(50, 15000);
    else if (what == "thick") at->thick = w.Number(50, 12000);
    else throw std::runtime_error("clouds: a cloud has base and thick, not " + what);
  }
  layers.erase(std::remove_if(layers.begin(), layers.end(), [](const CloudLayer &l) { return l.cover <= 0; }), layers.end());
  int volumes = 0, sheets = 0;
  for (const CloudLayer &l : layers) (l.kind->level < 2 ? volumes : sheets)++;
  if (volumes > 3 || sheets > 1) throw std::runtime_error("clouds: up to three kinds of low and middle clouds and one kind of high ones at a time");
  if (automatic && other) throw std::runtime_error("clouds: either auto or kinds of clouds");
  if (pattern != pattern_) ways_.clear();
  pattern_ = pattern;
  if (automatic) Auto();
  else if (other) given_ = std::move(layers), chosen_ = false;
}

void CloudClock::Step(double time, const rs_weather &w, const CloudTimes &t, const rs_wind &wind) {
  const double passed = time - time_;
  time_ = time;
  if (passed < 0) ways_.clear(), chosen_ = turning_ = false;
  const bool other = w.clouds != weather_.clouds || w.rain + w.snow != weather_.rain + weather_.snow || w.visibility != weather_.visibility;
  const double hours = std::fabs(std::remainder(t.hour - hour_, 24.0));
  // Another wind changes them within some minutes, not at once.
  if (chosen_ && std::fabs(wind.speed - blown_) > 0.5) turning_ = true;
  const double most = hours >= 0.25 ? 0.1 : 0.01 * std::max(passed, 0.0);
  const bool look = hours >= 0.25 || (turning_ && passed > 0);
  std::vector<CloudLayer> want = now_;
  if (Given()) want = given_, turning_ = false;
  else if (!chosen_ || other || look) want = CloudsFor(w, t, wind.speed), blown_ = wind.speed;
  // What the hour alone changes comes slowly: a kind goes before another takes its place. What somebody asked for is there at once.
  if (chosen_ && !other && !Given()) {
    if (look) {
      std::vector<CloudLayer> next;
      for (CloudLayer l : now_) {
        const auto same = std::find_if(want.begin(), want.end(), [&](const CloudLayer &q) { return q.kind == l.kind; });
        const double aim = same == want.end() ? 0 : same->cover;
        l.cover += std::clamp(aim - l.cover, -most, most);
        if (same != want.end()) l.base += (same->base - l.base) * 3 * most;
        if (aim > 0 || l.cover > 0.005) next.push_back(l);
      }
      const auto many = [&](bool high) { return std::count_if(next.begin(), next.end(), [&](const CloudLayer &q) { return (q.kind->level == 2) == high; }); };
      for (CloudLayer l : want) {
        const bool high = l.kind->level == 2;
        if (std::any_of(next.begin(), next.end(), [&](const CloudLayer &q) { return q.kind == l.kind; }) || many(high) >= (high ? 1 : 3)) continue;
        l.cover = std::min(l.cover, most), next.push_back(l);
      }
      const auto there = [&](const CloudLayer &q) { return std::any_of(next.begin(), next.end(), [&](const CloudLayer &p) { return p.kind == q.kind && std::fabs(p.cover - q.cover) < 1e-6; }); };
      if (next.size() == want.size() && std::all_of(want.begin(), want.end(), there)) turning_ = false;
      want = next;
    }
  }
  if (!chosen_ || other || hours >= 0.25) hour_ = t.hour;
  if (other) turning_ = false;
  chosen_ = true, weather_ = w, times_ = t, wind_ = wind;
  // Layers that stay keep their place on the sky.
  std::vector<Way> ways(want.size());
  for (size_t i = 0; i < want.size(); ++i) {
    double v[2], lean[2];
    CloudWind(wind, want[i], t.latitude, v), CloudLean(wind, want[i], t.latitude, lean);
    size_t old = 0;
    while (old < ways_.size() && now_[old].kind != want[i].kind) ++old;
    if (old < ways_.size()) {
      ways[i] = ways_[old];
      // A cloud is heavy: it takes the new wind on within a minute.
      const double part = 1 - std::exp(-std::max(passed, 0.0) / 20);
      for (int k = 0; k < 2; ++k) ways[i].speed[k] += (v[k] - ways[i].speed[k]) * part, ways[i].lean[k] += (lean[k] - ways[i].lean[k]) * part;
    } else {
      std::copy(v, v + 2, ways[i].speed), std::copy(lean, lean + 2, ways[i].lean);
      ways[i].along = std::hypot(v[0], v[1]) > 0.1 ? std::atan2(v[1], v[0]) : M_PI / 2 - (wind.direction + 180) * M_PI / 180;
      // Each pattern looks at another part of the map.
      for (int k = 0; k < 2; ++k) ways[i].drift[k] = std::fmod((pattern_ * 0.618034 + k * pattern_ * 0.414214), 1.0) * want[i].kind->period;
    }
    if (passed > 0) for (int k = 0; k < 2; ++k) ways[i].drift[k] += ways[i].speed[k] * passed;
  }
  now_ = std::move(want), ways_ = std::move(ways);
  Rain(w, wind);
}

double Showers::Share(const double p[3]) const {
  if (!map) return 1;
  const double fell = std::max(base - p[2], 0.0);
  double from[2], q[2];
  for (int k = 0; k < 2; ++k) from[k] = p[k] + lag[k] * fell - drift[k];
  ToMap(along, from, q);
  // The numbers stand for the middles of their squares.
  double f[2];
  int at[2];
  for (int k = 0; k < 2; ++k) {
    const double v = q[k] / period * kSide - 0.5, low = std::floor(v);
    f[k] = v - low, at[k] = static_cast<int>(std::fmod(low, kSide));
    if (at[k] < 0) at[k] += kSide;
  }
  const auto get = [&](int x, int y) { return (*map)[(at[1] + y) % kSide * kSide + (at[0] + x) % kSide] / 255.0; };
  const double here = (get(0, 0) * (1 - f[0]) + get(1, 0) * f[0]) * (1 - f[1]) + (get(0, 1) * (1 - f[0]) + get(1, 1) * f[0]) * f[1];
  return beside + (1 - beside) * here;
}

void CloudClock::Rain(const rs_weather &w, const rs_wind &wind) {
  int tower = -1;
  bool sheet = false;
  if (w.rain + w.snow > 0)
    for (size_t i = 0; i < now_.size(); ++i) {
      const std::string name = now_[i].kind->name;
      if (tower < 0 && now_[i].cover > 0.02 && (name == "cumulus_congestus" || name.rfind("cumulonimbus", 0) == 0)) tower = static_cast<int>(i);
      sheet |= (name == "nimbostratus" || name == "stratus") && now_[i].cover > 0.1;
    }
  if (tower < 0) {
    if (falls_.map) falls_.map = nullptr, falls_.layer = -1, ++falls_.version;
    falls_kind_ = nullptr;
    return;
  }
  const CloudLayer &l = now_[tower];
  Way &way = ways_[tower];
  if (l.kind != falls_kind_ || std::fabs(l.cover - falls_cover_) > 0.02) falls_.map = RainMap(*l.kind, l.cover), falls_kind_ = l.kind, falls_cover_ = l.cover, ++falls_.version;
  falls_.layer = tower, falls_.period = l.kind->period, falls_.base = l.base, falls_.along = way.along, falls_.beside = sheet ? 0.35 : 0;
  // Drops need some minutes to the ground, in air that is slower than their cloud. The wind between is the mean of that at 300 m and that of the cloud.
  const double low = wind.speed * WindProfile(300, wind.height, wind.roughness), from = wind.direction * M_PI / 180;
  const double below[2] = {-std::sin(from) * low, -std::cos(from) * low};
  for (int k = 0; k < 2; ++k) falls_.lag[k] = std::clamp((way.speed[k] - below[k]) / 2 / 7, -1.0, 1.0);
  if (way.fresh && pattern_ == 0) {
    // Who asks for a shower wants to stand in it: the first one is over the middle of the world. Then it moves on.
    const auto &map = *falls_.map;
    double best = -1, q[2] = {0, 0}, back[2];
    constexpr int n = Showers::kSide;
    for (int y = 0; y < n; ++y)
      for (int x = 0; x < n; ++x) {
        double sum = 0;
        for (int j = -3; j <= 3; ++j)
          for (int i = -3; i <= 3; ++i) sum += map[(y + j + n) % n * n + (x + i + n) % n];
        if (sum > best) best = sum, q[0] = (x + 0.5) / n * l.kind->period, q[1] = (y + 0.5) / n * l.kind->period;
      }
    ToMap(way.along, q, back);  // a mirror and a turn: it is its own reverse
    for (int k = 0; k < 2; ++k) way.drift[k] = falls_.lag[k] * l.base - back[k];
  }
  way.fresh = false;
  std::copy(way.drift, way.drift + 2, falls_.drift), std::copy(way.speed, way.speed + 2, falls_.speed);
}

void CloudClock::Out(rs_environment &e) const {
  e.cloud_count = 0;
  e.shower = falls_.layer, e.shower_version = falls_.version, e.shower_beside = falls_.beside, std::copy(falls_.lag, falls_.lag + 2, e.shower_lag);
  for (size_t i = 0; i < now_.size() && e.cloud_count < RS_MAX_CLOUDS; ++i) {
    const CloudLayer &l = now_[i];
    rs_cloud_layer &c = e.clouds[e.cloud_count++];
    c = {};
    std::snprintf(c.kind, sizeof c.kind, "%s", l.kind->name);
    c.level = l.kind->level, c.cover = l.cover, c.base = l.base, c.thick = l.thick, c.period = l.kind->period;
    c.takes = l.kind->takes, c.depth = l.kind->depth, c.along = ways_[i].along;
    std::copy(ways_[i].drift, ways_[i].drift + 2, c.drift), std::copy(ways_[i].lean, ways_[i].lean + 2, c.lean);
  }
}

std::vector<std::pair<std::string, std::string>> CloudClock::Values() const {
  std::vector<std::pair<std::string, std::string>> out;
  const auto text = [](double v) { std::ostringstream s; s << std::round(v * 1000) / 1000; return s.str(); };
  for (const CloudLayer &l : given_) {
    out.emplace_back(l.kind->name, text(l.cover));
    out.emplace_back(std::string(l.kind->name) + ".base", text(std::round(l.base))), out.emplace_back(std::string(l.kind->name) + ".thick", text(std::round(l.thick)));
  }
  if (pattern_) out.emplace_back("pattern", std::to_string(pattern_));
  return out;
}

std::string CloudClock::Tell() {
  if (!chosen_) Step(time_, rs_weather(weather_), CloudTimes(times_), rs_wind(wind_));
  std::ostringstream out;
  out << "auto=" << (Given() ? "no" : "yes") << " pattern=" << pattern_;
  for (const CloudLayer &l : now_)
    out << ' ' << l.kind->name << '=' << std::round(l.cover * 1000) / 1000 << ' ' << l.kind->name << ".base=" << std::round(l.base) << ' ' << l.kind->name
        << ".thick=" << std::round(l.thick);
  out << " kinds=\"";
  for (const CloudKind &k : CloudKinds()) out << (&k == &CloudKinds().front() ? "" : " ") << k.name;
  out << '"';
  return out.str();
}

}  // namespace robosim

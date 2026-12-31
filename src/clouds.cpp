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

std::vector<CloudLayer> CloudsFor(const rs_weather &w, const CloudTimes &t) {
  std::vector<CloudLayer> out;
  const double summer = Summer(t), share = std::clamp(w.clouds, 0.0, 1.0);
  const auto add = [&](const char *name, double cover) -> CloudLayer & {
    const CloudKind &k = CloudNamed(name);
    const bool rising = std::strncmp(name, "cumul", 5) == 0 && std::strcmp(name, "cumulus_fractus") != 0;
    out.push_back({&k, cover, rising ? Rises(t, k) : k.base * summer + k.winter * (1 - summer), k.thick});
    return out.back();
  };
  // Two layers that hide `share` of the sky together, when the first hides `first` of it.
  const auto rest = [&](double first) { return first >= 1 ? 0 : std::clamp(1 - (1 - share) / (1 - first), 0.0, 1.0); };
  const double falls = w.rain + w.snow;
  if (share <= 0) return out;
  if (w.rain >= 15) {
    add("cumulonimbus", share), add("cumulus_fractus", 0.3);
  } else if (falls >= 1) {
    // Showers of a summer afternoon come out of towers, the rain of all other days out of a sheet.
    if (share < 0.95) add("cumulus_congestus", share);
    else add("nimbostratus", share), add("cumulus_fractus", 0.3);
  } else if (falls > 0) {
    add(w.snow > 0 ? "nimbostratus" : "stratus", share);
  } else if (w.visibility > 0 && w.visibility < 3000 && share > 0.5) {
    add("stratus", share).base = 150;
  } else if (share >= 0.9) {
    if (summer < 0.35) add("stratus", share).base = 450;
    else add("stratocumulus", 0.85), add("altostratus", rest(0.85));
  } else if (share >= 0.6) {
    const bool heaps = summer > 0.4 && t.hour > 10 && t.hour < 18;
    const double first = share * 0.75;
    add(heaps ? "cumulus_mediocris" : "stratocumulus", first), add("altocumulus", rest(first));
  } else {
    // The sun lifts the heaps: flat before noon, highest in the afternoon, sinking in the evening. In winter they stay flat.
    const double lift = summer * std::clamp(std::sin(M_PI * (t.hour - 8) / 12), 0.0, 1.0);
    const bool day = t.hour > 7 && t.hour < 20;
    add(!day ? "stratocumulus" : lift > 0.45 && share > 0.2 ? "cumulus_mediocris" : "cumulus_humilis", share);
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
  if (passed < 0) ways_.clear(), chosen_ = false;
  const bool other = w.clouds != weather_.clouds || w.rain + w.snow != weather_.rain + weather_.snow || w.visibility != weather_.visibility;
  const double hours = std::fabs(std::remainder(t.hour - hour_, 24.0));
  std::vector<CloudLayer> want = now_;
  if (Given()) want = given_;
  else if (!chosen_ || other || hours >= 0.25) want = CloudsFor(w, t);
  // What the hour alone changes comes slowly: a kind goes before another takes its place. What somebody asked for is there at once.
  if (chosen_ && !other && !Given()) {
    if (hours >= 0.25) {
      std::vector<CloudLayer> next;
      for (CloudLayer l : now_) {
        const auto same = std::find_if(want.begin(), want.end(), [&](const CloudLayer &q) { return q.kind == l.kind; });
        const double aim = same == want.end() ? 0 : same->cover;
        l.cover += std::clamp(aim - l.cover, -0.1, 0.1);
        if (same != want.end()) l.base += (same->base - l.base) * 0.3;
        if (l.cover > 0.005) next.push_back(l);
      }
      const auto many = [&](bool high) { return std::count_if(next.begin(), next.end(), [&](const CloudLayer &q) { return (q.kind->level == 2) == high; }); };
      for (CloudLayer l : want) {
        const bool high = l.kind->level == 2;
        if (std::any_of(next.begin(), next.end(), [&](const CloudLayer &q) { return q.kind == l.kind; }) || many(high) >= (high ? 1 : 3)) continue;
        l.cover = std::min(l.cover, 0.1), next.push_back(l);
      }
      want = next;
    }
  }
  if (!chosen_ || other || hours >= 0.25) hour_ = t.hour;
  chosen_ = true, weather_ = w, times_ = t, wind_ = wind;
  // Layers that stay keep their place on the sky.
  std::vector<Way> ways(want.size());
  for (size_t i = 0; i < want.size(); ++i) {
    double v[2];
    CloudWind(wind, want[i], t.latitude, v);
    size_t old = 0;
    while (old < ways_.size() && now_[old].kind != want[i].kind) ++old;
    if (old < ways_.size()) {
      ways[i] = ways_[old];
    } else {
      ways[i].along = std::hypot(v[0], v[1]) > 0.1 ? std::atan2(v[1], v[0]) : M_PI / 2 - (wind.direction + 180) * M_PI / 180;
      // Each pattern looks at another part of the map.
      for (int k = 0; k < 2; ++k) ways[i].drift[k] = std::fmod((pattern_ * 0.618034 + k * pattern_ * 0.414214), 1.0) * want[i].kind->period;
    }
    if (passed > 0) for (int k = 0; k < 2; ++k) ways[i].drift[k] += v[k] * passed;
  }
  now_ = std::move(want), ways_ = std::move(ways);
}

void CloudClock::Out(rs_environment &e) const {
  e.cloud_count = 0;
  for (size_t i = 0; i < now_.size() && e.cloud_count < RS_MAX_CLOUDS; ++i) {
    const CloudLayer &l = now_[i];
    rs_cloud_layer &c = e.clouds[e.cloud_count++];
    c = {};
    std::snprintf(c.kind, sizeof c.kind, "%s", l.kind->name);
    c.level = l.kind->level, c.cover = l.cover, c.base = l.base, c.thick = l.thick, c.period = l.kind->period;
    c.takes = l.kind->takes, c.depth = l.kind->depth, c.along = ways_[i].along;
    std::copy(ways_[i].drift, ways_[i].drift + 2, c.drift);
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

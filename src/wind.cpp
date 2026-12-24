#include "wind_clock.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace robosim {
using gz::math::Vector3d;
namespace {
constexpr double kDegree = M_PI / 180, kPast = 60;

double From(const Vector3d &wind) {
  const double d = std::atan2(-wind.X(), -wind.Y()) / kDegree;
  return d < 0 ? d + 360 : d;
}
}  // namespace

Vector3d WindFrom(double degrees, double speed) { return {-speed * std::sin(degrees * kDegree), -speed * std::cos(degrees * kDegree), 0}; }

WindRecord WindRecord::Read(const std::string &path, double direction) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("wind: cannot read " + path);
  WindRecord out;
  // Which column is what; without a header: time, speed, direction, up.
  int time = 0, speed = 1, from = 2, up = 3, east = -1, north = -1;
  std::string line;
  int number = 0;
  bool first = true;
  while (std::getline(in, line)) {
    ++number;
    for (char &c : line)
      if (c == ';' || c == '\t' || c == ',' || c == '\r') c = ' ';
    std::istringstream words(line);
    std::vector<std::string> row;
    for (std::string w; words >> w;) row.push_back(w);
    if (row.empty() || row[0][0] == '#') continue;
    const auto wrong = [&](const std::string &what) { return std::runtime_error("wind: " + path + ", line " + std::to_string(number) + ": " + what); };
    if (first) {
      first = false;
      char *end = nullptr;
      std::strtod(row[0].c_str(), &end);
      if (*end) {
        time = speed = from = up = -1;
        for (size_t i = 0; i < row.size(); ++i) {
          std::string n = row[i];
          for (char &c : n) c = std::tolower(static_cast<unsigned char>(c));
          const auto has = [&](const char *part) { return n.find(part) != std::string::npos; };
          int *to = nullptr;
          if (has("dir")) to = &from;
          else if (has("speed")) to = &speed;
          else if (n == "u" || has("east")) to = &east;
          else if (n == "v" || has("north")) to = &north;
          else if (n == "w" || has("vert") || n.rfind("up", 0) == 0) to = &up;
          else if (n[0] == 't' || has("time")) to = &time;
          if (to && *to < 0) *to = static_cast<int>(i);
        }
        if (time < 0 || (speed < 0 && (east < 0 || north < 0)))
          throw wrong("the header needs time and speed (direction, up), or time, east and north (up)");
        continue;
      }
    }
    const auto value = [&](int column, double otherwise) {
      if (column < 0 || column >= static_cast<int>(row.size())) return otherwise;
      char *end = nullptr;
      const double v = std::strtod(row[column].c_str(), &end);
      if (*end || !std::isfinite(v)) throw wrong("not a number: " + row[column]);
      return v;
    };
    if (static_cast<int>(row.size()) <= std::max({time, speed, east, north})) throw wrong("too few columns");
    Point p{value(time, 0), {}};
    if (speed >= 0) {
      const double s = value(speed, 0);
      if (s < 0) throw wrong("a speed below 0");
      p.wind = WindFrom(value(from, direction), s);
      out.own_direction = from >= 0 && from < static_cast<int>(row.size());
    } else {
      p.wind = {value(east, 0), value(north, 0), 0}, out.own_direction = true;
    }
    p.wind.Z(value(up, 0));
    if (p.wind.Length() > 100) throw wrong("more than 100 m/s");
    if (!out.points.empty() && p.time + out.points[0].time <= out.points.back().time + out.points[0].time) throw wrong("the time does not go on");
    out.points.push_back(p);
    if (out.points.size() > 2'000'000) throw wrong("too long");
  }
  if (out.points.size() < 2) throw std::runtime_error("wind: " + path + " needs two lines with numbers at least");
  const double start = out.points[0].time;
  for (Point &p : out.points) p.time -= start, out.mean_speed += std::hypot(p.wind.X(), p.wind.Y()) / out.points.size();
  out.every = out.points.back().time / (out.points.size() - 1);
  out.length = out.points.back().time + out.every;
  return out;
}

Vector3d WindRecord::At(double t) const {
  t = std::fmod(t, length);
  if (t < 0) t += length;
  const auto after = std::upper_bound(points.begin(), points.end(), t, [](double v, const Point &p) { return v < p.time; });
  Vector3d now = after == points.end() ? points.back().wind : after->wind;
  if (after != points.end() && after != points.begin()) {
    const Point &a = *(after - 1);
    now = a.wind + (after->wind - a.wind) * ((t - a.time) / (after->time - a.time));
  }
  // The last seconds lead over to the first value, so the start of the next round is no jolt.
  const double seam = std::min(3.0, length / 10), into = (t - (length - seam)) / seam;
  if (into > 0) now += (points[0].wind - now) * (into * into * (3 - 2 * into));
  return now;
}

std::string FindWindRecord(const std::string &name, const std::string &world_folder) {
  namespace fs = std::filesystem;
  const char *home = std::getenv("HOME"), *more = std::getenv("ROBOSIM_WIND_PATH");
  std::vector<std::string> tries;
  if (name.rfind("~/", 0) == 0 && home) tries.push_back(home + name.substr(1));
  else if (name[0] == '/') tries.push_back(name);
  else {
    if (!world_folder.empty()) tries.push_back(world_folder + "/" + name);
    if (home) tries.push_back(std::string(home) + "/robosim/wind/" + name);
    std::istringstream folders(more ? more : "");
    for (std::string f; std::getline(folders, f, ':');)
      if (!f.empty()) tries.push_back(f + "/" + name);
  }
  std::error_code none;
  for (const auto &t : tries)
    for (const char *ending : {"", ".csv"})
      if (fs::is_regular_file(t + ending, none)) return t + ending;
  throw std::runtime_error("wind: there is no recording " + name + "; give a whole path, or put it into ~/robosim/wind");
}

rs_wind WindClock::Calm() {
  rs_wind w{};
  w.direction = 270, w.turbulence = 1, w.gust_every = 20, w.gust_duration = 4, w.height = 10, w.roughness = 0.03;
  return w;
}

void WindClock::Check(const rs_wind &w) {
  const auto in = [](const char *name, double v, double low, double high) {
    if (!(v >= low && v <= high)) throw std::runtime_error(std::string("wind: ") + name + " goes from " + std::to_string(low).substr(0, 5) + " to " + std::to_string(high).substr(0, 5));
  };
  in("speed", w.speed, 0, 60), in("direction", w.direction, -360, 720), in("turbulence", w.turbulence, 0, 5), in("gust", w.gust, 0, 40);
  in("gust_every", w.gust_every, 1, 3600), in("gust_duration", w.gust_duration, 0.2, 120), in("height", w.height, 1, 200), in("roughness", w.roughness, 0.0001, 3);
  if (w.roughness * 2 > w.height) throw std::runtime_error("wind: the roughness must be well below the height");
  if (!memchr(w.record, 0, sizeof w.record)) throw std::runtime_error("wind: the name of the recording is too long");
}

void WindClock::Set(const rs_wind &w, const std::string &folder) {
  Check(w);
  WindRecord record;
  if (w.record[0]) record = WindRecord::Read(FindWindRecord(w.record, folder), w.direction);
  const bool same = !std::strcmp(w.record, settings_.record);
  settings_ = w;
  record_ = std::move(record);
  if (!same) time_ = 0;
  Vector3d way = WindFrom(w.direction, 1);
  mean_speed_ = w.speed;
  if (!record_.points.empty()) {
    Vector3d sum;
    for (const auto &p : record_.points) sum += p.wind;
    if (std::hypot(sum.X(), sum.Y()) > 1e-6) way = sum;
    mean_speed_ = record_.mean_speed;
  }
  now_.on = w.speed > 0 || w.gust > 0 || !record_.points.empty();
  now_.height = w.height, now_.roughness = w.roughness, now_.along = std::atan2(way.Y(), way.X());
  now_.strength = w.turbulence * mean_speed_ * WindProfile(6.1, w.height, w.roughness);
  now_.filled = record_.points.empty() ? 0 : record_.every;
  if (w.gust > 0) next_gust_ = time_ + std::min(2.0, w.gust_every / 2);
  Step(time_, 0);
}

void WindClock::Gust(double speed, double duration) {
  if (!(speed > 0 && speed <= 40 && duration >= 0.2 && duration <= 120)) throw std::runtime_error("wind: a gust has 0 to 40 m/s and lasts 0.2 to 120 s");
  gusts_.push_back({time_, duration, speed});
  now_.on = true;
}

void WindClock::Restart() {
  time_ = 0, now_.drift = {}, gusts_.clear(), past_.clear(), random_.seed(1);
  next_gust_ = std::min(2.0, settings_.gust_every / 2);
}

// Gusts have the shape 1 - cos, as aircraft are certified with.
double WindClock::Blow(double time) {
  if (settings_.gust > 0 && time >= next_gust_) {
    const auto uniform = [&] { return (random_() + 0.5) / 4294967296.0; };
    gusts_.push_back({time, settings_.gust_duration * (0.7 + 0.6 * uniform()), settings_.gust * (0.6 + 0.4 * uniform())});
    next_gust_ = time + gusts_.back().duration - settings_.gust_every * std::log(uniform());
  }
  gusts_.erase(std::remove_if(gusts_.begin(), gusts_.end(), [&](const One &g) { return time > g.from + g.duration; }), gusts_.end());
  double sum = 0;
  for (const One &g : gusts_) sum += g.speed / 2 * (1 - std::cos(2 * M_PI * (time - g.from) / g.duration));
  return sum;
}

const WindNow &WindClock::Step(double, double passed) {
  time_ += passed;
  Vector3d mean = record_.points.empty() ? WindFrom(settings_.direction, settings_.speed) : record_.At(time_);
  const double flat = std::hypot(mean.X(), mean.Y()), gust = Blow(time_);
  if (gust > 0) mean += (flat > 1e-3 ? Vector3d(mean.X() / flat, mean.Y() / flat, 0) : WindFrom(settings_.direction, 1)) * gust;
  now_.mean = mean;
  if (!settings_.speed && !settings_.gust && record_.points.empty() && gusts_.empty()) now_.on = false;
  now_.drift += Vector3d(mean.X(), mean.Y(), 0) * passed;
  if (past_.empty() || time_ - past_.back()[0] >= 0.1) {
    const Vector3d here = field_.At(now_, {0, 0, settings_.height});
    past_.push_back({float(time_), float(std::hypot(here.X(), here.Y())), float(From(here))});
    while (past_.size() > size_t(kPast * 10)) past_.pop_front();
  }
  return now_;
}

void WindClock::Graph(size_t points, float *speed, float *direction, double *span, double *at) const {
  if (!record_.points.empty()) {
    *span = record_.length, *at = std::fmod(time_, record_.length);
    for (size_t i = 0; i < points; ++i) {
      const Vector3d w = record_.At(record_.length * i / points);
      speed[i] = float(std::hypot(w.X(), w.Y())), direction[i] = float(From(w));
    }
    return;
  }
  *span = kPast, *at = kPast;
  for (size_t i = 0; i < points; ++i) {
    const double t = time_ - kPast * (1 - double(i + 1) / points);
    const auto found = std::lower_bound(past_.begin(), past_.end(), t, [](const auto &p, double v) { return p[0] < v; });
    const bool none = past_.empty() || t < past_.front()[0] - 0.2;
    speed[i] = none ? 0 : (found == past_.end() ? past_.back() : *found)[1];
    direction[i] = none ? 0 : (found == past_.end() ? past_.back() : *found)[2];
  }
}

}  // namespace robosim

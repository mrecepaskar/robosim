#include "drops.hpp"

#include <algorithm>
#include <cmath>

#include "parallel.hpp"

namespace robosim {
namespace {
constexpr double kPi = 3.14159265358979;
constexpr double kLeast = 0.5;      // mm, smaller drops go around the camera with the air
constexpr double kEddies = 2;       // m/s, how the air whirls before a vehicle in the rain
constexpr double kWater = 1.333;    // refraction; ice has 1.31
constexpr double kTension = 0.072;  // N/m
constexpr double kHold = 0.35;      // the cosines of the angles before and behind a drop that is about to slide differ so much
// The heat of melting (334 kJ/kg) goes through the skin of a drop with 460 W/(m2 K) in a wind of 30 m/s: one that is 2 mm
// wide is ice after 7 s at 20 degrees below, and after 50 s at 3 below.
constexpr double kFreezing = 665;   // kelvin times seconds, for each mm of volume over surface
constexpr size_t kMost = 1600;      // drops

double Fall(double mm) { return 9.65 - 10.3 * std::exp(-0.6 * mm); }  // m/s, Atlas 1973
double Volume(double a, double h) { return kPi * h * (3 * a * a + h * h) / 6; }  // of a cap, mm3 or mg

// A cap of this volume whose edge stands at `angle`.
void Shape(double volume, double angle, double &a, double &h) {
  const double k = std::tan(angle / 2);
  a = std::cbrt(6 * volume / (kPi * k * (3 + k * k))), h = k * a;
}

const std::vector<float> &Linear() {
  static const std::vector<float> table = [] {
    std::vector<float> t(256);
    for (int i = 0; i < 256; ++i) t[i] = static_cast<float>(i <= 10 ? i / 255.0 / 12.92 : std::pow((i / 255.0 + 0.055) / 1.055, 2.4));
    return t;
  }();
  return table;
}
constexpr int kSteps = 16383;
const std::vector<uint8_t> &Shown() {
  static const std::vector<uint8_t> table = [] {
    std::vector<uint8_t> t(kSteps + 1);
    for (int i = 0; i <= kSteps; ++i) {
      const double v = static_cast<double>(i) / kSteps;
      t[i] = static_cast<uint8_t>(255 * (v <= 0.0031308 ? 12.92 * v : 1.055 * std::pow(v, 1 / 2.4) - 0.055) + 0.5);
    }
    return t;
  }();
  return table;
}

// What a surface of water that is tilted by a slope does to a ray that comes straight from the lens: how far it is bent
// (as a tangent), and what gets through. Steep ones throw it back, so the rim of a round drop is dark.
struct Bent { float tangent, through; };
const std::vector<Bent> &Bends() {
  static const std::vector<Bent> table = [] {
    std::vector<Bent> t(512);
    for (size_t i = 0; i < t.size(); ++i) {
      const double tilt = std::atan(static_cast<double>(i) / 128), out = kWater * std::sin(tilt);
      if (out >= 0.9995) {
        t[i] = {1.1f, 0};
        continue;
      }
      const double o = std::asin(out), ci = std::cos(tilt), co = std::cos(o);
      const double s = (kWater * ci - co) / (kWater * ci + co), p = (ci - kWater * co) / (ci + kWater * co);
      t[i] = {static_cast<float>(std::tan(o - tilt)), static_cast<float>(1 - (s * s + p * p) / 2)};
    }
    return t;
  }();
  return table;
}
}  // namespace

void RainHits(double rain, const std::array<double, 3> &way, const std::array<double, 3> &speed, Wetting &out) {
  out.slope = 4.1 * std::pow(std::max(rain, 0.01), -0.21);  // Marshall and Palmer 1948
  out.hits = 0;
  for (double mm = kLeast + 0.1; mm < 7; mm += 0.2) {
    // Drops come from ahead, and with eddies even to glass that looks away.
    const double towards = way[0] * speed[0] + way[1] * speed[1] + way[2] * (speed[2] + Fall(mm)), z = towards / kEddies;
    const double comes = kEddies * std::exp(-z * z / 2) / std::sqrt(2 * kPi) + towards * 0.5 * std::erfc(-z / std::sqrt(2.0));
    out.hits += 8000 * std::exp(-out.slope * mm) * 0.2 * std::max(comes, 0.0);
  }
}

LensDrops::LensDrops(double glass_mm, uint32_t seed) : glass_(glass_mm), random_(seed), cell_(glass_mm / 448), cover_random_(seed * 7919u + 5u), seed_(seed) {}

void LensDrops::Look(double tangent, double pupil_mm) {
  tangent_ = std::clamp(tangent, 0.01, 5.0), pupil_ = std::clamp(pupil_mm, 0.1, 0.24 * glass_);  // the rim of the grid is 1/8 wide
}

// The cells that a drop covers, and how high it is there. Its outline is not quite round.
template <typename Work>
void LensDrops::Each(const Drop &d, const Work &work) const {
  // Just after it has hit, it is a splash: wide and flat.
  const double fresh = d.age < 0.04 ? 1 + 1.6 * (1 - d.age / 0.04) : 1, a = d.a * fresh, h = d.h / (fresh * fresh);
  const double cx = d.x / cell_ + kWide / 2.0, cy = d.y / cell_ + kHigh / 2.0, r = a / cell_, reach = 1.2 * r + 1;
  const int x0 = std::max(0, static_cast<int>(cx - reach)), x1 = std::min(kWide - 1, static_cast<int>(cx + reach) + 1);
  const int y0 = std::max(0, static_cast<int>(cy - reach)), y1 = std::min(kHigh - 1, static_cast<int>(cy + reach) + 1);
  if (x0 > x1 || y0 > y1) return;
  const double ball = (a * a + h * h) / (2 * h), below = ball - h;  // the sphere that the cap is cut from
  const double cos0 = std::cos(d.turn[0]), sin0 = std::sin(d.turn[0]), cos1 = std::cos(d.turn[1]), sin1 = std::sin(d.turn[1]);
  for (int y = y0; y <= y1; ++y)
    for (int x = x0; x <= x1; ++x) {
      const double qx = (x + 0.5 - cx) / r, qy = (y + 0.5 - cy) / r, far = std::hypot(qx, qy);
      if (far > 1.2) continue;
      const double c = far > 1e-6 ? qx / far : 1, s = far > 1e-6 ? qy / far : 0, s2 = 2 * s * c, c2 = c * c - s * s, s3 = s2 * c + c2 * s, c3 = c2 * c - s2 * s;
      const double l = far / (1 + 0.1 * (s2 * cos0 + c2 * sin0) + 0.055 * (s3 * cos1 + c3 * sin1));
      if (l >= 1) continue;
      const double high = std::sqrt(std::max(ball * ball - l * l * a * a, 0.0)) - below;
      if (high > 0) work(static_cast<size_t>(y) * kWide + x, static_cast<float>(high));
    }
}

void LensDrops::Freeze(Layer &to, const Drop &d, double milk) {
  if (to.high.empty()) to.high.assign(size_t{kWide} * kHigh, 0), to.milk.assign(size_t{kWide} * kHigh, 0);
  to.any = true;
  // Ice is a little higher than the water was, and rough.
  const float rough = static_cast<float>(d.turn[0]) * 57;
  Each(d, [&](size_t at, float high) {
    const float grain = 0.5f + 0.5f * std::sin(static_cast<float>(at % kWide) * 1.9f + rough) * std::sin(static_cast<float>(at / kWide) * 2.3f - rough);
    high *= 1.0f + 0.12f * grain;
    to.high[at] += high, to.milk[at] += high * static_cast<float>(milk);
  });
}

// Frost makes clear ice near 0 degrees and white ice when it is colder, as air stays in it.
static double Milk(double cold) { return std::min(0.12 * std::exp(std::max(cold, 0.0) / 7), 4.0); }  // for each mm

void LensDrops::Cover(double ice) {
  ice = std::clamp(ice, 0.0, 1.0);
  if (ice == cover_) return;
  if (ice < cover_) asked_ = {}, covered_ = 0, cover_random_.seed(seed_ * 7919u + 5u);
  cover_ = ice;
  const auto any = [&] { return std::uniform_real_distribution<double>(0, 1)(cover_random_); };
  // Drops 0.6 to 3 % as wide as the picture: for a glass of 30 mm those of drizzle and rain.
  const int most = static_cast<int>(2600 * std::pow(ice, 1.5));
  for (; covered_ < most; ++covered_) {
    Drop d{};
    d.x = (any() - 0.5) * kWide * cell_, d.y = (any() - 0.5) * kHigh * cell_;
    d.a = glass_ * (0.006 + 0.03 * std::pow(any(), 3)), d.h = d.a * (0.2 + 0.3 * any()), d.age = 1;
    d.turn[0] = static_cast<float>(2 * kPi * any()), d.turn[1] = static_cast<float>(2 * kPi * any());
    Freeze(asked_, d, 18 / glass_);
  }
}

// The air around the nose of a vehicle stands still where it meets it and gets faster to all sides: 1.5 times as fast
// as the vehicle, at the side of a ball.
std::array<double, 2> LensDrops::Wind(double x, double y, const std::array<double, 3> &air) const {
  const double k = 2 * tangent_ / glass_, dx = x * k, dy = y * k, one = 1 / std::sqrt(dx * dx + dy * dy + 1);
  const double along = (air[0] * dx + air[1] * dy + air[2]) * one;
  const double much = along > 0 ? 0.3 : 1.5;  // little in the lee
  return {much * (air[0] - along * dx * one), much * (air[1] - along * dy * one)};
}

// Two that touch are one. Says whether the drop is still there.
bool LensDrops::Join(size_t which) {
  for (size_t i = 0; i < drops_.size(); ++i) {
    if (i == which) continue;
    Drop &d = drops_[which], &o = drops_[i];
    const double near = 0.9 * (d.a + o.a), dx = o.x - d.x, dy = o.y - d.y;
    if (std::fabs(dx) > near || std::fabs(dy) > near || dx * dx + dy * dy > near * near) continue;
    if (d.ice > 0.5 && o.ice > 0.5) continue;
    Drop &big = d.a * d.a * d.h > o.a * o.a * o.h ? d : o, &small = &big == &d ? o : d;
    const double v = Volume(big.a, big.h), w = Volume(small.a, small.h), part = w / (v + w);
    big.x += part * (small.x - big.x), big.y += part * (small.y - big.y), big.ice += part * (small.ice - big.ice);
    Shape(v + w, std::max(2 * std::atan(big.h / big.a), 0.6), big.a, big.h);
    const bool stays = &big == &d;
    if (!stays) std::swap(d, o);
    // The one that is left lies at `which`; the other one goes.
    drops_[i].a = 0;
    return true;
  }
  return false;
}

void LensDrops::Add(Drop d) {
  if (drops_.size() >= kMost) return;
  drops_.push_back(d);
  if (Join(drops_.size() - 1)) drops_.erase(std::remove_if(drops_.begin(), drops_.end(), [](const Drop &one) { return one.a <= 0; }), drops_.end());
}

void LensDrops::Rain(double passed, const Wetting &wetting) {
  const double wide = 1.16 * glass_, high = wide, mean = wetting.hits * wide * high * 1e-6 * passed;  // the rim too
  const double fast = std::hypot(wetting.air[0], wetting.air[1], wetting.air[2]);
  for (int n = mean > 0 ? std::min(std::poisson_distribution<int>(mean)(random_), 300) : 0; n > 0; --n) {
    double mm;
    do mm = std::min(kLeast - std::log1p(-Random()) / wetting.slope, 6.0);
    while (Random() * 9.65 > Fall(mm));
    Drop d{};
    d.x = (Random() - 0.5) * wide, d.y = (Random() - 0.5) * high, d.age = passed * Random();
    d.turn[0] = static_cast<float>(2 * kPi * Random()), d.turn[1] = static_cast<float>(2 * kPi * Random());
    d.ice = std::clamp(wetting.cold / 80, 0.0, 0.5);  // a part freezes at once
    // At 5 m/s most of it stays, at 30 a third; the rest splashes away, and some of that comes down beside it.
    const double all = kPi / 6 * mm * mm * mm, stays = 1 / (1 + std::pow((fast + 3) / 22, 1.5));
    const double angle = 0.6 + 0.6 * Random();
    Shape(all * stays, angle, d.a, d.h);
    const int parts = std::poisson_distribution<int>(6 * (1 - stays))(random_);
    for (int k = 0; k < parts; ++k) {
      Drop s = d;
      const double away = d.a * (1.4 + 3 * Random()), at = 2 * kPi * Random();
      s.x += away * std::cos(at), s.y += away * std::sin(at), s.age = 1;
      Shape(all * 0.03 * Random(), angle * 0.8, s.a, s.h);
      if (s.a > 0.05) Add(s);
    }
    Add(d);
  }
  // The droplets of a cloud below freezing: about a third of what lies ahead meets the glass, and is ice at once.
  if (wetting.cloud > 0 && wetting.cold > 0 && wetting.air[2] < 0) {
    const double grams = 0.3 * wetting.cloud * -wetting.air[2] * wide * high * 1e-6 * passed, grain = std::max(0.16, 2.5 * cell_), each = Volume(grain, 0.7 * grain) * 0.6e-3;
    for (int n = std::min(std::poisson_distribution<int>(grams / each)(random_), 4000); n > 0; --n) {
      Drop d{};
      d.x = (Random() - 0.5) * wide, d.y = (Random() - 0.5) * high, d.age = 1;
      const double k = 2 * tangent_ / glass_;
      if (Random() > 1 / (1 + k * k * (d.x * d.x + d.y * d.y))) continue;  // fewer at the sides
      d.a = grain * (0.7 + 0.6 * Random()), d.h = d.a * 0.7;
      d.turn[0] = static_cast<float>(2 * kPi * Random()), d.turn[1] = static_cast<float>(2 * kPi * Random());
      Freeze(grown_, d, 2 * Milk(wetting.cold));
    }
  }
}

void LensDrops::Move(double passed, const Wetting &wetting) {
  const double fast = std::hypot(wetting.air[0], wetting.air[1], wetting.air[2]), airy = std::sqrt((fast + 1) / 31);
  const size_t there = drops_.size();
  std::vector<Drop> left;
  for (size_t i = 0; i < there; ++i) {
    Drop &d = drops_[i];
    if (d.a <= 0) continue;
    d.age += passed;
    d.ice = std::clamp(d.ice + passed * wetting.cold * airy / (kFreezing * std::max(d.h * (3 * d.a * d.a + d.h * d.h) / (6 * (d.a * d.a + d.h * d.h)), 0.01)), 0.0, 1.0);
    if (d.ice >= 1) {
      Freeze(grown_, d, Milk(wetting.cold));
      d.a = 0;
      continue;
    }
    // The air at half its humidity takes up 6 g in a cubic metre, and little while it rains: a drop of 2 mm is gone after
    // two minutes of fast flight, and after ten in a light wind. The rim holds it, its height goes; when it is flat it draws back.
    if (wetting.cold <= 0) {
      d.h -= 1.6e-4 * (wetting.hits > 0 ? 0.1 : 1) * (2 + 0.5 * std::sqrt((fast / 2 + 0.5) * d.a / 0.0075)) / (2 * d.a) * passed;
      if (d.h < 0.12 * d.a) d.a = d.h / 0.12;
      if (d.h < 0.01 || d.a < 0.06) {
        d.a = 0;
        continue;
      }
    }
    const double volume = Volume(d.a, d.h), hold = kTension * 2 * d.a * 1e-3 * kHold * (1 + 25 * d.ice);
    const auto wind = Wind(d.x, d.y, wetting.air);
    const double w = std::hypot(wind[0], wind[1]);
    // It stands in the slow air at the glass.
    const double push = 0.5 * 1.25 * w * w * 1.4 * d.a * d.h * 1e-6 * d.h / (d.h + 0.3), weight = volume * 1e-6 * 9.81;
    const double fx = (w > 0 ? push * wind[0] / w : 0) + weight * wetting.down[0], fy = (w > 0 ? push * wind[1] / w : 0) + weight * wetting.down[1], f = std::hypot(fx, fy);
    if (f <= hold) continue;
    const double way = std::min(30 * (f / hold - 1), 500.0) * passed;
    d.x += way * fx / f, d.y += way * fy / f, d.run += way;
    // What it leaves behind breaks into small ones.
    for (int k = 0; k < 6 && d.run > 2.2 * d.a; ++k) {
      d.run -= d.a * (0.8 + 1.6 * Random());
      Drop s = d;
      s.x -= d.run * fx / f, s.y -= d.run * fy / f, s.run = 0;
      s.x += 0.3 * d.a * (Random() - 0.5), s.y += 0.3 * d.a * (Random() - 0.5);
      s.turn[0] = static_cast<float>(2 * kPi * Random());
      const double v = volume * (0.004 + 0.02 * Random());
      Shape(v, 0.5, s.a, s.h);
      Shape(std::max(Volume(d.a, d.h) - v, 1e-6), std::max(2 * std::atan(d.h / d.a), 0.3), d.a, d.h);
      if (s.a > 0.05) left.push_back(s);
    }
    Join(i);
  }
  const double edge = 0.62 * glass_;
  drops_.erase(std::remove_if(drops_.begin(), drops_.end(), [&](const Drop &d) { return d.a <= 0 || std::fabs(d.x) > edge || std::fabs(d.y) > edge; }), drops_.end());
  for (const Drop &d : left)
    if (drops_.size() < kMost) drops_.push_back(d);
  // Ice melts, and what is little of it goes at once.
  if (wetting.cold < 0 && grown_.any) {
    const float less = static_cast<float>(0.0015 * -wetting.cold * airy * passed);
    float most = 0;
    for (size_t i = 0; i < grown_.high.size(); ++i) {
      const float before = grown_.high[i], now = std::max(before - less, 0.0f);
      grown_.high[i] = now, most = std::max(most, now);
      if (before > 0) grown_.milk[i] *= now / before;
    }
    if (most <= 0) grown_ = {};
  }
}

void LensDrops::Step(int64_t time, const Wetting &wetting) {
  if (last_ < 0 || time < last_) drops_.clear(), grown_ = {}, last_ = time;
  double passed = std::min((time - last_) * 1e-9, 60.0);
  last_ = time;
  for (const double step = std::max(0.05, passed / 60); passed > 1e-9; passed -= step) {
    const double now = std::min(step, passed);
    Rain(now, wetting), Move(now, wetting);
  }
}

double LensDrops::Ice() const {
  if (!grown_.any) return 0;
  double sum = 0;
  for (int y = kHigh / 4; y < kHigh * 3 / 4; ++y)
    for (int x = kWide / 4; x < kWide * 3 / 4; ++x) sum += grown_.high[static_cast<size_t>(y) * kWide + x];
  return sum / (kWide / 2.0 * kHigh / 2.0);
}

void LensDrops::Paint(uint8_t *rgb, uint32_t width, uint32_t height) {
  if ((drops_.empty() && !grown_.any && !asked_.any) || width < 16 || height < 16) return;
  // Only the rows of the grid that the picture looks through.
  const int far_rows = std::min(kHigh / 2 - 2, static_cast<int>((glass_ * height / width + pupil_) / 2 / cell_) + 3), row0 = kHigh / 2 - far_rows, row1 = kHigh / 2 + far_rows;
  // How high water and ice stand.
  std::vector<float> high(size_t{kWide} * kHigh, 0), milk;
  for (const Drop &d : drops_) Each(d, [&](size_t at, float h) { high[at] = std::max(high[at], h); });
  // Drops that touch have no crease between them.
  std::vector<float> soft = high;
  for (int y = row0; y < row1; ++y)
    for (int x = 1; x + 1 < kWide; ++x) {
      const size_t at = static_cast<size_t>(y) * kWide + x;
      if (high[at] > 0) soft[at] = (4 * high[at] + high[at - 1] + high[at + 1] + high[at - kWide] + high[at + kWide]) / 8;
    }
  high.swap(soft);
  for (const Layer *ice : {&grown_, &asked_}) {
    if (!ice->any) continue;
    if (milk.empty()) milk.assign(high.size(), 0);
    for (size_t i = static_cast<size_t>(row0 - 1) * kWide; i < static_cast<size_t>(row1 + 1) * kWide; ++i) high[i] += ice->high[i], milk[i] += ice->milk[i];
  }
  // Drops that are freezing get white from outside.
  for (const Drop &d : drops_)
    if (d.ice > 0.05) {
      if (milk.empty()) milk.assign(high.size(), 0);
      Each(d, [&](size_t at, float h) { milk[at] += h * static_cast<float>(d.ice * 0.4); });
    }

  // What each place of the glass does to light. A ray that is bent by less than a pixel or so is not bent at all.
  struct Cell { float dx, dy, through, white; };
  std::vector<Cell> cells(high.size(), Cell{0, 0, -1, 0});
  const auto &bends = Bends();
  const float per = static_cast<float>(1 / (2 * cell_)), to_pixels = static_cast<float>(width / (2 * tangent_)), least = 2.0f / to_pixels;
  std::vector<int> wet(size_t{kWide + 1} * (kHigh + 1), 0);  // how many such places are above and to the left
  InParts(size_t{10001}, [&](size_t from, size_t to) {
    const size_t rows = row1 - row0;
    for (size_t y = row0 + from * rows / 10001; y < row0 + to * rows / 10001; ++y)
      for (int x = 1; x + 1 < kWide; ++x) {
        const size_t at = y * kWide + x;
        const float sx = (high[at + 1] - high[at - 1]) * per, sy = (high[at + kWide] - high[at - kWide]) * per, slope = std::hypot(sx, sy);
        const float white = milk.empty() || milk[at] <= 0 ? 0.0f : 1 - std::exp(-milk[at]);
        if (slope < 1e-4f && white < 0.004f) continue;
        const Bent &b = bends[std::min(static_cast<size_t>(slope * 128 + 0.5f), bends.size() - 1)];
        if (b.tangent < least && white < 0.004f) continue;
        // Up the slope: the surface falls away from the middle of a drop, and the ray is bent back over it.
        const float k = slope > 1e-6f ? b.tangent / slope : 0;
        cells[at] = {sx * k, sy * k, b.through, white};
      }
  });
  for (int y = row0; y < kHigh; ++y)
    for (int x = 0, line = 0; x < kWide; ++x) {
      line += cells[static_cast<size_t>(y) * kWide + x].through >= 0;
      wet[static_cast<size_t>(y + 1) * (kWide + 1) + x + 1] = wet[static_cast<size_t>(y) * (kWide + 1) + x + 1] + line;
    }

  // The picture as the glass sees it, small and in amounts of light.
  const auto &linear = Linear();
  const auto &shown = Shown();
  const int step = std::max<int>(2, width / 120), w = static_cast<int>(width) / step, h = static_cast<int>(height) / step;
  std::vector<float> small(size_t{3} * w * h);
  InParts(size_t{10001}, [&](size_t from, size_t to) {
    for (size_t y = from * h / 10001; y < to * h / 10001; ++y)
      for (int x = 0; x < w; ++x) {
        float sum[3] = {};
        int n = 0;
        for (int j = 0; j < step; j += 2)
          for (int i = 0; i < step; i += 2, ++n)
            for (int k = 0; k < 3; ++k) sum[k] += linear[rgb[3 * ((y * step + j) * width + size_t(x) * step + i) + k]];
        for (int k = 0; k < 3; ++k) small[3 * (y * w + x) + k] = sum[k] / static_cast<float>(n);
      }
  });
  float all[3] = {};
  for (size_t i = 0; i < small.size(); ++i) all[i % 3] += small[i] * 3 / static_cast<float>(small.size());

  // Through the opening of the lens: how much of the sharp picture is left, and what comes from elsewhere.
  constexpr int kRays = 80;
  int disc[kRays][2];
  const double r = pupil_ / 2 / cell_;
  for (int n = 0; n < kRays; ++n) {
    const double far = r * std::sqrt((n + 0.5) / kRays), at = 2.39996323 * n;
    disc[n][0] = static_cast<int>(std::lround(far * std::cos(at))), disc[n][1] = static_cast<int>(std::lround(far * std::sin(at)));
  }
  const int coarse = std::clamp(static_cast<int>(pupil_ / glass_ * width / 11), 2, 16), gw = static_cast<int>(width) / coarse + 2, gh = static_cast<int>(height) / coarse + 2;
  std::vector<float> clear(size_t(gw) * gh), light(size_t{3} * gw * gh);
  const double mm = glass_ / width;
  InParts(size_t{10001}, [&](size_t from, size_t to) {
    for (size_t gy = from * gh / 10001; gy < to * gh / 10001; ++gy)
      for (int gx = 0; gx < gw; ++gx) {
        const double px = gx * coarse, py = static_cast<double>(gy) * coarse;
        const int cx = static_cast<int>((px - width / 2.0) * mm / cell_ + kWide / 2.0), cy = static_cast<int>((py - height / 2.0) * mm / cell_ + kHigh / 2.0);
        const size_t at = gy * gw + gx;
        const int wide = static_cast<int>(r) + 2, x0 = std::clamp(cx - wide, 0, kWide), x1 = std::clamp(cx + wide, 0, kWide), y0 = std::clamp(cy - wide, 0, kHigh), y1 = std::clamp(cy + wide, 0, kHigh);
        const auto until = [&](int x, int y) { return wet[static_cast<size_t>(y) * (kWide + 1) + x]; };
        if (until(x1, y1) - until(x0, y1) - until(x1, y0) + until(x0, y0) == 0) {
          clear[at] = 1;
          continue;
        }
        int free = 0;
        float sum[3] = {};
        for (const auto &ray : disc) {
          const int x = cx + ray[0], y = cy + ray[1];
          if (x < 0 || y < 0 || x >= kWide || y >= kHigh) {
            ++free;
            continue;
          }
          const Cell &c = cells[static_cast<size_t>(y) * kWide + x];
          if (c.through < 0) {
            ++free;
            continue;
          }
          const float u = std::clamp((static_cast<float>(px) + c.dx * to_pixels) / static_cast<float>(step) - 0.5f, 0.0f, static_cast<float>(w) - 1.001f);
          const float v = std::clamp((static_cast<float>(py) + c.dy * to_pixels) / static_cast<float>(step) - 0.5f, 0.0f, static_cast<float>(h) - 1.001f);
          const int i = static_cast<int>(u), j = static_cast<int>(v);
          const float a = u - static_cast<float>(i), b = v - static_cast<float>(j), *p = &small[3 * (static_cast<size_t>(j) * w + i)], *q = p + 3 * w;
          for (int k = 0; k < 3; ++k) {
            const float seen = (p[k] * (1 - a) + p[k + 3] * a) * (1 - b) + (q[k] * (1 - a) + q[k + 3] * a) * b;
            // Thrown back at the rim, it shows the dark inside; white ice glows with the light of all around.
            sum[k] += (1 - c.white) * (seen * c.through + 0.03f * all[k] * (1 - c.through)) + c.white * 0.8f * all[k];
          }
        }
        clear[at] = static_cast<float>(free) / kRays;
        for (int k = 0; k < 3; ++k) light[3 * at + k] = sum[k] / kRays;
      }
  });
  // Few rays leave some grain where the ice is rough. The opening is much wider than a step of this grid, so little is lost.
  const auto even = [&](std::vector<float> &of, int parts) {
    std::vector<float> was = of;
    const size_t line = static_cast<size_t>(gw) * parts;
    for (size_t y = 0; y < static_cast<size_t>(gh); ++y)
      for (size_t i = parts; i + parts < line; ++i) of[y * line + i] = 0.25f * (was[y * line + i - parts] + was[y * line + i + parts]) + 0.5f * was[y * line + i];
    was = of;
    for (size_t y = 1; y + 1 < static_cast<size_t>(gh); ++y)
      for (size_t i = 0; i < line; ++i) of[y * line + i] = 0.25f * (was[(y - 1) * line + i] + was[(y + 1) * line + i]) + 0.5f * was[y * line + i];
  };
  for (int pass = 0; pass < 2; ++pass) even(clear, 1), even(light, 3);

  InParts(size_t{width} * height, [&](size_t from, size_t to) {
    for (size_t row = from / width; row < to / width; ++row) {
      const float v = static_cast<float>(row) / static_cast<float>(coarse);
      const size_t j = static_cast<size_t>(v);
      const float b = v - static_cast<float>(j);
      for (size_t col = 0; col < width; ++col) {
        const float u = static_cast<float>(col) / static_cast<float>(coarse);
        const size_t i = static_cast<size_t>(u), at = j * gw + i, under = at + gw;
        const float a = u - static_cast<float>(i);
        const float w00 = (1 - a) * (1 - b), w01 = a * (1 - b), w10 = (1 - a) * b, w11 = a * b;
        const float free = clear[at] * w00 + clear[at + 1] * w01 + clear[under] * w10 + clear[under + 1] * w11;
        if (free > 0.9999f) continue;
        uint8_t *p = rgb + 3 * (row * width + col);
        for (int k = 0; k < 3; ++k) {
          const float more = light[3 * at + k] * w00 + light[3 * at + 3 + k] * w01 + light[3 * under + k] * w10 + light[3 * under + 3 + k] * w11;
          p[k] = shown[static_cast<size_t>(std::clamp(linear[p[k]] * free + more, 0.0f, 1.0f) * kSteps + 0.5f)];
        }
      }
    }
  });
}

}  // namespace robosim

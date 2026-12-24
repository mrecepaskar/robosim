#include "drops.hpp"

#include <algorithm>
#include <cmath>

namespace robosim {
namespace {
constexpr double kPi = 3.14159265358979, kDrop = 0.0015, kFall = 5.5;  // metres; metres per second
}

double RainHits(double rain, const std::array<double, 3> &way, const std::array<double, 3> &speed) {
  const double on_ground = rain / 3.6e6 / (kPi / 6 * kDrop * kDrop * kDrop);
  const double towards = way[0] * speed[0] + way[1] * speed[1] + way[2] * (speed[2] + kFall);
  // Even glass that looks away gets some by wind and splashes.
  return on_ground * std::max(towards / kFall, 0.1);
}

void LensDrops::Step(int64_t time, const Wetting &wetting) {
  if (last_ < 0 || time < last_) drops_.clear(), last_ = time;
  const double now = time * 1e-9, passed = std::min((time - last_) * 1e-9, 60.0);
  last_ = time;
  for (auto &d : drops_) d.x += wetting.down[0] * d.speed * passed, d.y += wetting.down[1] * d.speed * passed;
  const double glass = glass_ * 1e-3, mean = wetting.hits * kPi / 4 * glass * glass * passed;
  for (int n = mean > 0 ? std::min(std::poisson_distribution<int>(mean)(random_), 200) : 0; n > 0; --n) {
    Drop d{};
    const double r = std::sqrt(Random()), a = 2 * kPi * Random();
    d.x = r * std::cos(a), d.y = r * std::sin(a);
    // On the glass a drop is about twice as wide as in the air.
    const double wide = kDrop * (1.2 + 1.6 * Random());
    d.radius = wide / glass;
    d.speed = wide > 0.0034 ? 0.004 / glass * Random() : 0;
    d.end = now - passed * Random() + 8 - 10 * std::log1p(-Random());
    d.turn[0] = 2 * kPi * Random(), d.turn[1] = 2 * kPi * Random();
    // Two that touch are one.
    for (auto &old : drops_)
      if (std::hypot(old.x - d.x, old.y - d.y) < 0.6 * (old.radius + d.radius)) {
        old.radius = std::min(std::cbrt(std::pow(old.radius, 3) + std::pow(d.radius, 3)), 0.006 / glass);
        old.speed = std::max(old.speed, 0.004 / glass * Random()), old.end = std::max(old.end, d.end);
        d.radius = 0;
        break;
      }
    if (d.radius > 0) drops_.push_back(d);
  }
  drops_.erase(std::remove_if(drops_.begin(), drops_.end(), [&](const Drop &d) { return d.end < now || std::hypot(d.x, d.y) > 1.5; }), drops_.end());
}

void LensDrops::Paint(uint8_t *rgb, uint32_t width, uint32_t height) {
  if (drops_.empty() || width < 16 || height < 16) return;
  const int w = 48, h = std::max<int>(8, 48 * height / width);
  small_.assign(size_t{3} * w * h, 0);
  std::vector<float> weight(size_t(w) * h, 0);
  for (uint32_t y = 0; y < height; y += 2)
    for (uint32_t x = 0; x < width; x += 2) {
      const size_t at = size_t(y * h / height) * w + x * w / width;
      for (int k = 0; k < 3; ++k) small_[3 * at + k] += rgb[3 * (size_t{y} * width + x) + k];
      weight[at] += 1;
    }
  for (size_t i = 0; i < weight.size(); ++i)
    for (int k = 0; k < 3; ++k) small_[3 * i + k] /= std::max(weight[i], 1.0f);
  const auto sample = [&](double u, double v, int k) {
    u = std::clamp(u, 0.0, w - 1.001), v = std::clamp(v, 0.0, h - 1.001);
    const int x = static_cast<int>(u), y = static_cast<int>(v);
    const double a = u - x, b = v - y;
    const float *p = &small_[3 * (size_t(y) * w + x) + k];
    return (p[0] * (1 - a) + p[3] * a) * (1 - b) + (p[3 * w] * (1 - a) + p[3 * w + 3] * a) * b;
  };
  const double half = width / 2.0;
  for (const auto &d : drops_) {
    const double r = d.radius * half, cx = half + d.x * half, cy = height / 2.0 + d.y * half, reach = 1.25 * r;
    const int x0 = std::max(0, static_cast<int>(cx - reach)), x1 = std::min<int>(width, static_cast<int>(cx + reach) + 1);
    const int y0 = std::max(0, static_cast<int>(cy - reach)), y1 = std::min<int>(height, static_cast<int>(cy + reach) + 1);
    const double cos0 = std::cos(d.turn[0]), sin0 = std::sin(d.turn[0]), cos1 = std::cos(d.turn[1]), sin1 = std::sin(d.turn[1]);
    for (int y = y0; y < y1; ++y)
      for (int x = x0; x < x1; ++x) {
        const double qx = (x + 0.5 - cx) / r, qy = (y + 0.5 - cy) / r, far = std::hypot(qx, qy), c = far > 0 ? qx / far : 1, s = far > 0 ? qy / far : 0;
        const double s2 = 2 * s * c, c2 = c * c - s * s, s3 = s2 * c + c2 * s, c3 = c2 * c - s2 * s;
        const double l = far / (1 + 0.09 * (s2 * cos0 + c2 * sin0) + 0.05 * (s3 * cos1 + c3 * sin1));
        const double t = std::clamp((1.1 - l) / 0.35, 0.0, 1.0), cover = t * t * (3 - 2 * t);
        if (cover <= 0) continue;
        const double u = w * (0.5 - 0.48 * qx), v = h * (0.5 - 0.48 * qy), light = 1.04 - 0.4 * l * l * l * l;
        uint8_t *p = rgb + 3 * (size_t(y) * width + x);
        for (int k = 0; k < 3; ++k)
          p[k] = static_cast<uint8_t>(std::clamp(p[k] * (1 - cover) + sample(u, v, k) * light * cover + 0.5, 0.0, 255.0));
      }
  }
}

}  // namespace robosim

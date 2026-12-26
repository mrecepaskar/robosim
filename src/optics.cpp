#include "optics.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <sstream>
#include <stdexcept>

#include "ray_sensors.hpp"

namespace robosim {
namespace {

struct Key {
  const char *name;
  double Optics::*value;
  double least, most;
};
constexpr Key kKeys[] = {
    {"f_number", &Optics::f_number, 0, 64},     {"focus", &Optics::focus, 0, 1e6},       {"sensor", &Optics::sensor, 0.5, 100}, {"shutter", &Optics::shutter, 0, 1},
    {"iso", &Optics::iso, 1, 1e6},              {"ev", &Optics::ev, -10, 10},            {"bloom", &Optics::bloom, 0, 10},      {"flare", &Optics::flare, 0, 10},
    {"vignetting", &Optics::vignetting, 0, 1},  {"aberration", &Optics::aberration, -50, 50}, {"blur", &Optics::blur, 0, 50},   {"rolling", &Optics::rolling, 0, 0.5},
    {"dirt", &Optics::dirt, 0, 1},              {"scratches", &Optics::scratches, 0, 1}, {"crack", &Optics::crack, 0, 1},       {"mist", &Optics::mist, 0, 1},
    {"ice", &Optics::ice, 0, 1},                    {"dead", &Optics::dead, 0, 0.5}};

float Mix(const std::vector<uint8_t> &rgb, uint32_t width, uint32_t height, float x, float y, int k) {
  x = std::clamp(x, 0.0f, static_cast<float>(width - 1)), y = std::clamp(y, 0.0f, static_cast<float>(height - 1));
  const auto i = std::min(static_cast<uint32_t>(x), width - 2), j = std::min(static_cast<uint32_t>(y), height - 2);
  const float a = x - static_cast<float>(i), b = y - static_cast<float>(j);
  const uint8_t *p = &rgb[3 * (size_t{j} * width + i) + k], *q = p + 3 * size_t{width};
  return (p[0] * (1 - a) + p[3] * a) * (1 - b) + (q[0] * (1 - a) + q[3] * a) * b;
}

uint8_t Byte(float v) { return static_cast<uint8_t>(std::clamp(v + 0.5f, 0.0f, 255.0f)); }

}  // namespace

bool Optics::Changes() const {
  return vignetting > 0 || aberration != 0 || blur > 0 || rolling > 0 || dirt > 0 || scratches > 0 || crack > 0 || mist > 0 || ice > 0 || dead > 0 || iso > 100;
}

bool Optics::Set(const std::string &key, const std::string &text) {
  if (key == "exposure") {
    if (text != "auto" && text != "manual") throw std::runtime_error("exposure is auto or manual");
    manual = text == "manual";
    if (manual && shutter <= 0) shutter = 0.005;
    if (manual && f_number <= 0) f_number = 2.8;
    return true;
  }
  const auto at = std::find_if(std::begin(kKeys), std::end(kKeys), [&](const Key &k) { return key == k.name; });
  if (at == std::end(kKeys)) return false;
  char *end = nullptr;
  double v = std::strtod(text.c_str(), &end);
  if (end != text.c_str() && *end == '/') {  // shutter=1/500
    const char *below = end + 1;
    v /= std::strtod(below, &end);
  }
  if (text.empty() || *end || !(v >= at->least && v <= at->most)) {
    std::ostringstream out;
    out << key << " goes from " << at->least << " to " << at->most << ", not " << text;
    throw std::runtime_error(out.str());
  }
  this->*(at->value) = v;
  return true;
}

std::string Optics::Tell() const {
  std::ostringstream out;
  out << "exposure=" << (manual ? "manual" : "auto");
  for (const Key &k : kKeys) out << ' ' << k.name << '=' << this->*(k.value);
  return out.str();
}

void GlassAndSensor::Prepare(uint32_t width, uint32_t height) {
  width_ = width, height_ = height;
  clear_.clear(), shine_.clear(), shift_.clear(), dead_.clear();
  std::mt19937 dice(seed_ * 7919u + 13u);  // the same faults at every size
  std::uniform_real_distribution<float> any(0, 1);
  const size_t count = size_t{width} * height;
  const float wide = static_cast<float>(width), high = static_cast<float>(height);
  if (optics_.dirt > 0 || optics_.scratches > 0 || optics_.crack > 0 || optics_.vignetting > 0) clear_.assign(count, 1), shine_.assign(count, 0);

  // Specks before the glass are far out of focus: soft discs. Most are small.
  const int specks = static_cast<int>(std::lround(90 * optics_.dirt));
  for (int n = 0; n < specks; ++n) {
    const float cx = any(dice) * wide, cy = any(dice) * high, r = wide * (0.006f + 0.045f * std::pow(any(dice), 3.0f)), dark = (0.25f + 0.55f * any(dice)) * static_cast<float>(0.4 + 0.6 * optics_.dirt);
    const int x0 = std::max(0, static_cast<int>(cx - 1.4f * r)), x1 = std::min<int>(width - 1, static_cast<int>(cx + 1.4f * r)), y0 = std::max(0, static_cast<int>(cy - 1.4f * r)),
              y1 = std::min<int>(height - 1, static_cast<int>(cy + 1.4f * r));
    for (int y = y0; y <= y1; ++y)
      for (int x = x0; x <= x1; ++x) {
        const float d = std::hypot(static_cast<float>(x) - cx, static_cast<float>(y) - cy) / r, part = dark * std::clamp((1.4f - d) / 0.8f, 0.0f, 1.0f);
        const size_t i = size_t(y) * width + x;
        clear_[i] *= 1 - part, shine_[i] = std::max(shine_[i], 0.25f * part);  // dust also scatters light
      }
  }
  const auto line = [&](float x, float y, float to_x, float to_y, float half, float part, bool bends) {
    const float length = std::hypot(to_x - x, to_y - y);
    if (length < 1) return;
    const float ux = (to_x - x) / length, uy = (to_y - y) / length, reach = bends ? half * 6 : half * 2;
    const int x0 = std::max(0, static_cast<int>(std::min(x, to_x) - reach)), x1 = std::min<int>(width - 1, static_cast<int>(std::max(x, to_x) + reach)),
              y0 = std::max(0, static_cast<int>(std::min(y, to_y) - reach)), y1 = std::min<int>(height - 1, static_cast<int>(std::max(y, to_y) + reach));
    for (int j = y0; j <= y1; ++j)
      for (int i = x0; i <= x1; ++i) {
        const float dx = static_cast<float>(i) - x, dy = static_cast<float>(j) - y, along = dx * ux + dy * uy, off = dx * uy - dy * ux;
        if (along < 0 || along > length || std::fabs(off) > reach) continue;
        const size_t at = size_t(j) * width + i;
        const float near = part * std::exp(-off * off / (half * half));
        clear_[at] *= 1 - near, shine_[at] = std::min(1.0f, std::max(shine_[at], 1.1f * near));
        if (bends && off > 0) {  // the broken piece stands a little askew
          const float push = (1 - off / reach) * wide * 0.006f;
          shift_[2 * at] = static_cast<int16_t>(std::lround(push * uy)), shift_[2 * at + 1] = static_cast<int16_t>(std::lround(-push * ux));
        }
      }
  };
  for (int n = static_cast<int>(std::lround(45 * optics_.scratches)); n > 0; --n) {
    const float x = any(dice) * wide, y = any(dice) * high, turn = 6.283f * any(dice), length = wide * (0.03f + 0.3f * any(dice) * any(dice)), bow = 0.5f * (any(dice) - 0.5f);
    const float half = std::max(0.6f, wide * 0.0008f * (0.5f + any(dice))), part = (0.12f + 0.4f * any(dice));
    float px = x, py = y;
    for (int k = 1; k <= 8; ++k) {  // slightly bent
      const float a = turn + bow * static_cast<float>(k) / 8, qx = px + std::cos(a) * length / 8, qy = py + std::sin(a) * length / 8;
      line(px, py, qx, qy, half, part, false);
      px = qx, py = qy;
    }
  }
  if (optics_.crack > 0) {
    shift_.assign(2 * count, 0);
    const float x = wide * (0.25f + 0.5f * any(dice)), y = high * (0.25f + 0.5f * any(dice));
    const int arms = 4 + static_cast<int>(std::lround(8 * optics_.crack));
    for (int n = 0; n < arms; ++n) {
      float a = 6.283f * (static_cast<float>(n) + 0.7f * any(dice)) / static_cast<float>(arms), px = x, py = y;
      const float length = wide * static_cast<float>(0.15 + 0.7 * optics_.crack) * (0.4f + 0.6f * any(dice));
      for (int k = 0; k < 10; ++k) {
        a += 0.5f * (any(dice) - 0.5f);
        const float qx = px + std::cos(a) * length / 10, qy = py + std::sin(a) * length / 10;
        line(px, py, qx, qy, std::max(0.8f, wide * 0.0012f), 0.75f, true);
        px = qx, py = qy;
      }
    }
  }
  if (optics_.vignetting > 0) {
    const float far = std::hypot(wide, high) / 2;
    for (size_t i = 0; i < count; ++i) {
      const float r = std::hypot(static_cast<float>(i % width) + 0.5f - wide / 2, static_cast<float>(i / width) + 0.5f - high / 2) / far;
      // As the fourth power of the cosine falls, scaled so that the corner loses what was asked.
      const float t = r * r, fall = t * (2 - t) * 0.5f + 0.5f * t * t;
      clear_[i] *= 1 - static_cast<float>(optics_.vignetting) * fall;
    }
  }
  if (optics_.ice > 0) {
    Freeze();
    ice_now_.resize(ice_when_.size());
    for (size_t i = 0; i < ice_now_.size(); ++i) ice_now_[i] = ice_thick_[i] * std::clamp((static_cast<float>(optics_.ice) - ice_when_[i]) / 0.05f, 0.0f, 1.0f);
  }
  for (size_t n = static_cast<size_t>(std::llround(optics_.dead * static_cast<double>(count))); n > 0; --n) dead_.push_back(static_cast<uint32_t>(any(dice) * static_cast<float>(count - 1)));
}

void GlassAndSensor::Work(std::vector<uint8_t> &rgb, uint32_t width, uint32_t height, const std::array<double, 4> &pinhole, const Turning &turning) {
  if (!optics_.Changes() || width < 2 || height < 2) return;
  if (width != width_ || height != height_) Prepare(width, height);
  if (optics_.rolling > 0) Roll(rgb, pinhole, turning);
  if (optics_.blur > 0) Soften(rgb);
  if (optics_.aberration != 0) Fringe(rgb);
  if (!clear_.empty() || optics_.mist > 0) Soil(rgb);
  if (optics_.ice > 0) Ice(rgb);
  if (optics_.iso > 100 || !dead_.empty()) Sense(rgb);
}

// Each row shows its own moment. While that lasts the camera turns; how far things are does not matter for a turn.
void GlassAndSensor::Roll(std::vector<uint8_t> &rgb, const std::array<double, 4> &pinhole, const Turning &w) const {
  if (std::fabs(w[0]) + std::fabs(w[1]) + std::fabs(w[2]) < 1e-5) return;
  const auto [fx, fy, cx, cy] = pinhole;
  const std::vector<uint8_t> in = rgb;
  InParts(height_, [&](size_t from, size_t to) {
    for (size_t row = from; row < to; ++row) {
      const double late = ((static_cast<double>(row) + 0.5) / height_ - 0.5) * optics_.rolling;
      for (uint32_t col = 0; col < width_; ++col) {
        const double x = (col + 0.5 - cx) / fx, y = (static_cast<double>(row) + 0.5 - cy) / fy;
        // What a turning camera sees moves so, in focal lengths a second.
        const double u = x * y * w[0] - (1 + x * x) * w[1] + y * w[2], v = (1 + y * y) * w[0] - x * y * w[1] - x * w[2];
        const auto px = static_cast<float>(col - fx * u * late), py = static_cast<float>(static_cast<double>(row) - fy * v * late);
        for (int k = 0; k < 3; ++k) rgb[3 * (row * width_ + col) + k] = Byte(Mix(in, width_, height_, px, py, k));
      }
    }
  });
}

void GlassAndSensor::Soften(std::vector<uint8_t> &rgb) const {
  const int reach = std::max(1, static_cast<int>(std::ceil(2.6 * optics_.blur)));
  std::vector<float> weight(reach + 1);
  float sum = 0;
  for (int k = 0; k <= reach; ++k) weight[k] = static_cast<float>(std::exp(-k * k / (2 * optics_.blur * optics_.blur))), sum += k ? 2 * weight[k] : weight[k];
  for (float &v : weight) v /= sum;
  const int wide = static_cast<int>(width_), high = static_cast<int>(height_);
  std::vector<float> half(rgb.size());
  InParts(height_, [&](size_t from, size_t to) {
    for (size_t row = from; row < to; ++row)
      for (int x = 0; x < wide; ++x)
        for (int k = 0; k < 3; ++k) {
          const uint8_t *p = &rgb[3 * row * width_ + k];
          float v = weight[0] * p[3 * x];
          for (int r = 1; r <= reach; ++r) v += weight[r] * static_cast<float>(p[3 * std::max(0, x - r)] + p[3 * std::min(wide - 1, x + r)]);
          half[3 * (row * width_ + x) + k] = v;
        }
  });
  InParts(height_, [&](size_t from, size_t to) {
    std::vector<float> line(3 * size_t{width_});
    for (size_t row = from; row < to; ++row) {
      const int y = static_cast<int>(row);
      for (size_t i = 0; i < line.size(); ++i) line[i] = weight[0] * half[row * line.size() + i];
      for (int r = 1; r <= reach; ++r) {
        const float *above = &half[std::max(0, y - r) * line.size()], *below = &half[std::min(high - 1, y + r) * line.size()];
        for (size_t i = 0; i < line.size(); ++i) line[i] += weight[r] * (above[i] + below[i]);
      }
      for (size_t i = 0; i < line.size(); ++i) rgb[row * line.size() + i] = Byte(line[i]);
    }
  });
}

// Red gets a little larger than green, and blue smaller.
void GlassAndSensor::Fringe(std::vector<uint8_t> &rgb) const {
  const std::vector<uint8_t> in = rgb;
  const float cx = static_cast<float>(width_ - 1) / 2, cy = static_cast<float>(height_ - 1) / 2, step = static_cast<float>(optics_.aberration) / 2 / std::hypot(cx, cy);
  InParts(height_, [&](size_t from, size_t to) {
    for (size_t row = from; row < to; ++row)
      for (uint32_t col = 0; col < width_; ++col) {
        const float dx = static_cast<float>(col) - cx, dy = static_cast<float>(row) - cy;
        for (int k = 0; k < 3; k += 2) {
          const float by = k ? step : -step;
          rgb[3 * (row * width_ + col) + k] = Byte(Mix(in, width_, height_, cx + dx * (1 + by), cy + dy * (1 + by), k));
        }
      }
  });
}

void GlassAndSensor::Soil(std::vector<uint8_t> &rgb) const {
  // The light that dirt and mist spread: the picture, without any detail.
  const uint32_t step = std::max(4u, width_ / 40), wide = width_ / step + 2, high = height_ / step + 2;
  std::vector<float> spread(3 * size_t{wide} * high), sum(size_t{wide} * high);
  for (uint32_t y = 0; y < height_; y += 2)
    for (uint32_t x = 0; x < width_; x += 2) {
      const size_t to = size_t{y / step} * wide + x / step, at = size_t{y} * width_ + x;
      for (int k = 0; k < 3; ++k) spread[3 * to + k] += rgb[3 * at + k];
      sum[to] += 1;
    }
  float mean[3] = {}, all = 0;
  for (size_t i = 0; i < sum.size(); ++i) {
    for (int k = 0; k < 3; ++k) mean[k] += spread[3 * i + k];
    all += sum[i];
  }
  for (float &m : mean) m /= std::max(all, 1.0f);
  for (size_t i = 0; i < sum.size(); ++i)
    for (int k = 0; k < 3; ++k) spread[3 * i + k] = sum[i] > 0 ? spread[3 * i + k] / sum[i] : mean[k];
  for (int pass = 0; pass < 3; ++pass) {  // softer still
    const auto old = spread;
    for (uint32_t y = 0; y < high; ++y)
      for (uint32_t x = 0; x < wide; ++x)
        for (int k = 0; k < 3; ++k) {
          float v = 0;
          for (int j = -1; j <= 1; ++j)
            for (int i = -1; i <= 1; ++i) v += old[3 * (size_t(std::clamp<int>(y + j, 0, high - 1)) * wide + std::clamp<int>(x + i, 0, wide - 1)) + k];
          spread[3 * (size_t{y} * wide + x) + k] = v / 9;
        }
  }
  const std::vector<uint8_t> in = shift_.empty() ? std::vector<uint8_t>() : rgb;
  const auto mist = static_cast<float>(optics_.mist);
  InParts(height_, [&](size_t from, size_t to) {
    for (size_t row = from; row < to; ++row)
      for (uint32_t col = 0; col < width_; ++col) {
        const size_t i = row * width_ + col;
        const float u = (static_cast<float>(col) + 0.5f) / static_cast<float>(step) - 0.5f, v = (static_cast<float>(row) + 0.5f) / static_cast<float>(step) - 0.5f;
        const uint32_t a = std::min(static_cast<uint32_t>(std::max(u, 0.0f)), wide - 2), b = std::min(static_cast<uint32_t>(std::max(v, 0.0f)), high - 2);
        const float s = std::clamp(u - static_cast<float>(a), 0.0f, 1.0f), t = std::clamp(v - static_cast<float>(b), 0.0f, 1.0f);
        for (int k = 0; k < 3; ++k) {
          const float *p = &spread[3 * (size_t{b} * wide + a) + k], *q = p + 3 * size_t{wide};
          const float glow = (p[0] * (1 - s) + p[3] * s) * (1 - t) + (q[0] * (1 - s) + q[3] * s) * t;
          float now = rgb[3 * i + k];
          if (!in.empty() && (shift_[2 * i] || shift_[2 * i + 1]))
            now = in[3 * (size_t(std::clamp<int>(static_cast<int>(row) + shift_[2 * i + 1], 0, height_ - 1)) * width_ + std::clamp<int>(static_cast<int>(col) + shift_[2 * i], 0, width_ - 1)) + k];
          // Thickest in the middle, where the glass is coldest and the drops smallest.
          now = now * (1 - mist) + mist * (0.55f * glow + 0.45f * mean[k]);
          if (!clear_.empty()) now = now * clear_[i] + shine_[i] * glow;
          rgb[3 * i + k] = Byte(now);
        }
      }
  });
}

// Ice creeps in from the rim: needles with branches at 60 degrees, as water freezes, and a fine rime between them.
void GlassAndSensor::Freeze() {
  const uint32_t wide = std::min(width_, 640u), high = std::max(2u, wide * height_ / width_);
  if (wide == ice_wide_ && high == ice_high_) return;
  ice_wide_ = wide, ice_high_ = high;
  std::mt19937 dice(seed_ * 104729u + 7u);  // whatever else is broken
  std::uniform_real_distribution<float> any(0, 1);
  const float w = static_cast<float>(wide), h = static_cast<float>(high), far = std::hypot(w, h) / 2;
  const auto from_rim = [&](float x, float y) {  // 0 in the corners, 1 in the middle
    return 1 - std::hypot(x - w / 2, y - h / 2) / far;
  };
  // Slow waves, so that the front is ragged.
  float wave[8][4];
  for (int n = 0; n < 8; ++n) {
    const float a = 6.283f * any(dice), often = 6.283f * (1.2f + 1.1f * static_cast<float>(n)) / w;
    wave[n][0] = often * std::cos(a), wave[n][1] = often * std::sin(a), wave[n][2] = 6.283f * any(dice), wave[n][3] = 0.07f / (1 + 0.45f * static_cast<float>(n));
  }
  const auto ragged = [&](float x, float y) {
    float sum = 0;
    for (const auto &one : wave) sum += one[3] * std::sin(one[0] * x + one[1] * y + one[2]);
    return sum;
  };
  std::vector<float> grain(size_t{wide} * high);
  for (float &g : grain) g = any(dice);
  ice_when_.resize(grain.size()), ice_thick_.resize(grain.size());
  for (uint32_t y = 0; y < high; ++y)
    for (uint32_t x = 0; x < wide; ++x) {
      const size_t i = size_t{y} * wide + x;
      const float in = from_rim(static_cast<float>(x), static_cast<float>(y));
      ice_when_[i] = std::max(0.02f, 0.12f + 0.95f * in + ragged(static_cast<float>(x), static_cast<float>(y)));
      ice_thick_[i] = 0.42f + 0.3f * grain[i];
    }
  const auto needle = [&](float x, float y, float to_x, float to_y, float half, float begins, float ends, float thick) {
    const float length = std::max(std::hypot(to_x - x, to_y - y), 0.1f), ux = (to_x - x) / length, uy = (to_y - y) / length, reach = 2 * half + 1;
    const int x0 = std::max(0, static_cast<int>(std::min(x, to_x) - reach)), x1 = std::min<int>(wide - 1, static_cast<int>(std::max(x, to_x) + reach)),
              y0 = std::max(0, static_cast<int>(std::min(y, to_y) - reach)), y1 = std::min<int>(high - 1, static_cast<int>(std::max(y, to_y) + reach));
    for (int j = y0; j <= y1; ++j)
      for (int i = x0; i <= x1; ++i) {
        const float dx = static_cast<float>(i) - x, dy = static_cast<float>(j) - y, along = std::clamp(dx * ux + dy * uy, 0.0f, length), off = std::hypot(dx - along * ux, dy - along * uy) / half;
        const float near = thick * std::exp(-off * off);
        if (near < 0.2f) continue;
        const size_t at = size_t(j) * wide + i;
        ice_when_[at] = std::min(ice_when_[at], begins + (ends - begins) * along / length);
        ice_thick_[at] = std::max(ice_thick_[at], near);
      }
  };
  // Each needle starts somewhere, runs towards the middle or astray, and carries shorter ones.
  for (int n = 0; n < 230; ++n) {
    float x = any(dice) * w, y = any(dice) * h, in = from_rim(x, y);
    if (in > 0.75f * any(dice) + 0.1f) continue;
    float a = std::atan2(h / 2 - y, w / 2 - x) + 1.6f * (any(dice) - 0.5f), when = std::max(0.0f, 0.02f + 0.9f * in + ragged(x, y));
    const float length = w * (0.06f + 0.2f * any(dice)), bow = 0.05f * (any(dice) - 0.5f), size = 0.7f + 0.9f * any(dice);
    const int steps = std::max(4, static_cast<int>(length / 5));
    for (int k = 0; k < steps; ++k) {
      const float part = static_cast<float>(k) / static_cast<float>(steps), step = length / static_cast<float>(steps), later = when + 0.75f * step / far;
      a += bow + 0.05f * (any(dice) - 0.5f);
      const float qx = x + std::cos(a) * step, qy = y + std::sin(a) * step;
      needle(x, y, qx, qy, size * (1.5f - part), when, later, 1.0f);
      for (const float side : {-1.0f, 1.0f}) {
        const float out = length * 0.32f * (1 - part) * (0.4f + 0.6f * any(dice)), b = a + side * 1.047f;
        needle(qx, qy, qx + std::cos(b) * out, qy + std::sin(b) * out, 0.75f * size, later, later + 0.9f * out / far, 0.85f);
      }
      x = qx, y = qy, when = later;
    }
  }
}

// Ice spreads the light and bends what is left of it.
void GlassAndSensor::Ice(std::vector<uint8_t> &rgb) const {
  const std::vector<uint8_t> in = rgb;
  const float to_x = static_cast<float>(ice_wide_) / static_cast<float>(width_), to_y = static_cast<float>(ice_high_) / static_cast<float>(height_);
  const uint32_t step = std::max(4u, width_ / 24), wide = (width_ + step - 1) / step, high = (height_ + step - 1) / step;
  std::vector<float> spread(3 * size_t{wide} * high), sum(size_t{wide} * high);
  float mean[3] = {};
  for (uint32_t y = 0; y < height_; y += 3)
    for (uint32_t x = 0; x < width_; x += 3) {
      const size_t to = size_t{y / step} * wide + x / step, at = size_t{y} * width_ + x;
      for (int k = 0; k < 3; ++k) spread[3 * to + k] += in[3 * at + k];
      sum[to] += 1;
    }
  float all = 0;
  for (size_t i = 0; i < sum.size(); ++i) {
    for (int k = 0; k < 3; ++k) mean[k] += spread[3 * i + k], spread[3 * i + k] /= std::max(sum[i], 1.0f);
    all += sum[i];
  }
  for (float &m : mean) m /= std::max(all, 1.0f);
  const float white = (mean[0] + mean[1] + mean[2]) / 3, bends = static_cast<float>(width_) * 0.008f;
  const auto grid = [](const std::vector<float> &of, uint32_t w, uint32_t h, int parts, int k, float x, float y) {
    x = std::clamp(x, 0.0f, static_cast<float>(w) - 1.001f), y = std::clamp(y, 0.0f, static_cast<float>(h) - 1.001f);
    const auto i = static_cast<uint32_t>(x), j = static_cast<uint32_t>(y);
    const float a = x - static_cast<float>(i), b = y - static_cast<float>(j);
    const float *p = &of[parts * (size_t{j} * w + i) + k], *q = p + size_t(parts) * w;
    return (p[0] * (1 - a) + p[parts] * a) * (1 - b) + (q[0] * (1 - a) + q[parts] * a) * b;
  };
  InParts(height_, [&](size_t from, size_t to) {
    for (size_t row = from; row < to; ++row)
      for (uint32_t col = 0; col < width_; ++col) {
        const float u = (static_cast<float>(col) + 0.5f) * to_x - 0.5f, v = (static_cast<float>(row) + 0.5f) * to_y - 0.5f;
        const auto ice = [&](float x, float y) { return grid(ice_now_, ice_wide_, ice_high_, 1, 0, x, y); };
        const float here = (2 * ice(u, v) + ice(u - 1, v) + ice(u + 1, v) + ice(u, v - 1) + ice(u, v + 1)) / 6;
        if (here < 0.004f) continue;
        const float px = static_cast<float>(col) + bends * (ice(u + 1, v) - ice(u - 1, v)), py = static_cast<float>(row) + bends * (ice(u, v + 1) - ice(u, v - 1));
        const float s = (static_cast<float>(col) + 0.5f) / static_cast<float>(step) - 0.5f, t = (static_cast<float>(row) + 0.5f) / static_cast<float>(step) - 0.5f;
        for (int k = 0; k < 3; ++k) {
          const float glow = 0.45f * grid(spread, wide, high, 3, k, s, t) + 0.2f * mean[k] + 0.35f * white;
          rgb[3 * (row * width_ + col) + k] = Byte(Mix(in, width_, height_, px, py, k) * (1 - 0.9f * here) + here * (1.02f * glow + 14));
        }
      }
  });
}

void GlassAndSensor::Sense(std::vector<uint8_t> &rgb) {
  if (optics_.iso > 100) {
    if (normal_.empty()) {
      std::normal_distribution<float> bell;
      normal_.resize(1 << 16);
      for (float &v : normal_) v = bell(random_);
    }
    // Few photons vary more: the noise of light grows with its root, that of the electronics with the gain. A small
    // sensor gathers about 10000 electrons for white at ISO 100; the root is taken in linear light and brought back.
    const double gain = optics_.iso / 100;
    float sigma[256];
    for (int v = 0; v < 256; ++v) {
      const double light = std::pow(v / 255.0, 2.2), noise = std::sqrt(light * gain / 10000 + std::pow(2.5e-4 * gain, 2));
      const double slope = std::min(std::pow(std::max(light, 1e-3), 1 / 2.2 - 1) / 2.2, 8.0);
      sigma[v] = static_cast<float>(255 * noise * slope);
    }
    const uint32_t start = random_();
    InParts(height_, [&](size_t from, size_t to) {
      for (size_t row = from; row < to; ++row) {
        std::minstd_rand own(start ^ static_cast<uint32_t>(row * 2654435761u));
        own.discard(3);
        for (size_t i = 3 * row * width_; i < 3 * (row + 1) * width_; ++i) rgb[i] = Byte(static_cast<float>(rgb[i]) + sigma[rgb[i]] * normal_[own() >> 7 & 0xffff]);
      }
    });
  }
  for (const uint32_t i : dead_) {
    const uint8_t v = i % 3 ? 0 : 255;  // most stay dark, some always shine
    for (int k = 0; k < 3; ++k) rgb[3 * size_t{i} + k] = v;
  }
}

}  // namespace robosim

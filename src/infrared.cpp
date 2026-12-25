#include "infrared.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace robosim {
namespace {
constexpr double kStefan = 5.670374e-8;
double Dot(const Vec3 &a, const Vec3 &b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double Mix(double a, double b, double t) { return a + (b - a) * t; }
/// How many times the air above one place a slanting way passes (Kasten and Young 1989).
double AirMass(double rise) {
  const double degrees = std::asin(std::clamp(rise, 0.0, 1.0)) * 180 / M_PI;
  return 1 / (std::max(rise, 0.0) + 0.50572 * std::pow(degrees + 6.07995, -1.6364));
}
}  // namespace

Band BandNamed(const std::string &name) {
  for (const Band b : {Band::kNir, Band::kSwir, Band::kMwir, Band::kLwir, Band::kVisible})
    if (name == NameOf(b)) return b;
  throw std::runtime_error("the band of an infrared camera is nir, swir, mwir, lwir or visible, not " + name);
}

const char *NameOf(Band band) {
  constexpr const char *names[] = {"nir", "swir", "mwir", "lwir", "visible"};
  return names[static_cast<int>(band)];
}

Glow::Glow(Band band) {
  constexpr double kEnds[5][2] = {{0.7e-6, 1.0e-6}, {0.9e-6, 1.7e-6}, {3e-6, 5e-6}, {8e-6, 14e-6}, {0.4e-6, 0.7e-6}};
  const auto [from, to] = kEnds[static_cast<int>(band)];
  constexpr double h = 6.62607015e-34, c = 299792458, k = 1.380649e-23;
  constexpr int kSteps = 60;
  for (int t = 0; t <= 2500; ++t) {
    double sum = 0;
    for (int i = 0; i <= kSteps && t > 0; ++i) {
      const double l = from + (to - from) * i / kSteps;
      sum += (i == 0 || i == kSteps ? 0.5 : 1) * 2 * h * c * c / std::pow(l, 5) / std::expm1(h * c / (l * k * t));
    }
    table_.push_back(sum * (to - from) / kSteps);
  }
}

double Glow::Radiance(double kelvin) const {
  const double t = std::clamp(kelvin, 0.0, static_cast<double>(table_.size()) - 1.001);
  const auto i = static_cast<size_t>(t);
  return Mix(table_[i], table_[i + 1], t - static_cast<double>(i));
}

double Glow::Kelvin(double radiance) const {
  if (radiance >= table_.back()) return static_cast<double>(table_.size()) - 1;
  const auto above = std::upper_bound(table_.begin(), table_.end(), std::max(radiance, 0.0));
  if (above == table_.begin()) return 0;
  const auto i = static_cast<size_t>(above - table_.begin()) - 1;
  return static_cast<double>(i) + (radiance - table_[i]) / (table_[i + 1] - table_[i]);
}

const Glow &GlowOf(Band band) {
  static const Glow all[] = {Glow(Band::kNir), Glow(Band::kSwir), Glow(Band::kMwir), Glow(Band::kLwir), Glow(Band::kVisible)};
  return all[static_cast<int>(band)];
}

Skin SkinOf(Band band, const std::array<float, 3> &colour, double metallic, double wet, double snow) {
  const double r = colour[0], g = colour[1], b = colour[2];
  const double bright = std::clamp(0.2126 * r + 0.7152 * g + 0.0722 * b, 0.0, 1.0);
  // Only plants are usually green in this way; green paint is taken for one, too.
  const double plant = std::clamp((g - std::max(r, b)) / (g + 1e-3) * 5, 0.0, 1.0) * (1 - metallic);
  Skin s;
  s.absorbs = Mix(1 - 0.9 * bright, 0.75, plant), s.evaporates = 0.55 * plant;
  switch (band) {
    case Band::kNir: s.reflects = Mix(std::min(0.04 + 1.1 * bright, 0.9), 0.5, plant); break;
    case Band::kSwir: s.reflects = Mix(std::min(0.08 + 1.1 * bright, 0.9), 0.28, plant); break;
    case Band::kMwir: s.reflects = Mix(0.1, 0.05, plant); break;
    case Band::kLwir: s.reflects = Mix(0.06, 0.03, plant); break;
    case Band::kVisible: s.reflects = std::min(0.01 + bright, 0.95); break;
  }
  if (metallic > 0) {
    s.absorbs = Mix(s.absorbs, 0.45, metallic);
    s.reflects = Mix(s.reflects, SeesHeat(band) ? 0.7 : 0.6, metallic);
  }
  if (wet > 0) {
    constexpr double kLeft[] = {0.7, 0.35, 0.4, 0.5, 0.65};  // water takes much of the longer waves
    s.reflects *= Mix(1, kLeft[static_cast<int>(band)], wet);
    s.absorbs = Mix(s.absorbs, 0.93, 0.7 * wet), s.evaporates = Mix(s.evaporates, 0.7, wet);
  }
  if (snow > 0) {
    constexpr double kSnow[] = {0.8, 0.3, 0.03, 0.02, 0.9};
    s.reflects = Mix(s.reflects, kSnow[static_cast<int>(band)], snow);
    s.absorbs = Mix(s.absorbs, 0.15, snow);
  }
  return s;
}

Outdoors::Outdoors(Band band, const Air &air, double kelvin) : band_(band), air_(air), kelvin_(kelvin) {
  const int b = static_cast<int>(band);
  const double celsius = AirAt(0) - 273.15;
  const double vapour = air.humidity * 6.112 * std::exp(17.62 * celsius / (243.12 + celsius));  // hPa, Magnus
  const double water = 216.7 * vapour / AirAt(0);                                             // g/m3

  // Kruse's rule with Kim's numbers for thick fog: drops of fog take all bands alike, haze takes the long ones less.
  const double haze = std::max(air.extinction - air.rain - air.snow, 0.0);
  if (haze > 0) {
    constexpr double kMicrons[] = {0.85, 1.3, 4, 10, 0.55};
    const double km = 3.912 / haze / 1000;
    const double q = km > 50 ? 1.6 : km > 6 ? 1.3 : km > 1 ? 0.16 * km + 0.34 : km > 0.5 ? km - 0.5 : 0;
    takes_ = haze * std::pow(kMicrons[b] / 0.55, -q);
  }
  constexpr double kGas[] = {0.02, 0.04, 0.10, 0.04, 0.04}, kWater[] = {0.001, 0.004, 0.012, 0.016, 0};  // per km; per km and g/m3
  takes_ += air.rain + air.snow + (kGas[b] + kWater[b] * water) / 1000;

  // The clear sky is cold because little air lies in the way; the water in it hangs 2.2 km deep.
  thick_ = band == Band::kMwir ? 0.25 + 0.022 * water : 0.10 + 0.035 * water;
  const double open = (1 - 0.85 * air.clouds) * std::exp(-haze * 100);
  back_ = kStefan * std::pow(AirAt(0), 4) * std::max(1 - (0.52 + 0.065 * std::sqrt(vapour)), 0.0) * open;

  const double length = std::sqrt(air.sun[0] * air.sun[0] + air.sun[1] * air.sun[1] + air.sun[2] * air.sun[2]);
  if (length > 0) to_sun_ = {-air.sun[0] / length, -air.sun[1] / length, -air.sun[2] / length};
  if (length > 0 && to_sun_[2] > 0) {
    const double clear = 1361 * std::pow(0.7, std::pow(AirMass(to_sun_[2]), 0.678));
    const double comes = (1 - air.clouds * air.clouds) * std::exp(-haze * 300 / std::max(to_sun_[2], 0.1));
    direct_ = clear * comes;
    diffuse_ = clear * (0.1 + 0.25 * to_sun_[2] * (1 - comes));
    constexpr double kShare[] = {0.27, 0.25, 0.012, 0.0015, 0.43}, kSky[] = {0.4, 0.15, 0, 0, 1.6};  // the blue sky is dark in the infrared, clouds are not
    in_band_ = kShare[b] * direct_;
    sky_band_ = kShare[b] * clear * (0.1 * kSky[b] + (SeesHeat(band) ? 0 : 0.25 * to_sun_[2] * (1 - comes)));
  } else if (length > 0 && to_sun_[2] > -0.2) {  // dusk
    sky_band_ = SeesHeat(band) ? 0 : 0.5 * std::pow(1 + to_sun_[2] / 0.2, 6);
  }
  // Air high up glows weakly at night, most of all in SWIR.
  if (!SeesHeat(band)) sky_band_ += (band == Band::kSwir ? 3e-4 : 2e-5) * (1 - 0.8 * air.clouds);
  haze_ = (0.2 * in_band_ + sky_band_) / M_PI;
}

double Outdoors::Surface(const Skin &skin, const Vec3 &normal, double z, double sun, double sky) const {
  const double air = AirAt(z), view = sky * (1 + normal[2]) / 2;
  const double gets = skin.absorbs * (1 - skin.evaporates) * (direct_ * sun * std::max(Dot(normal, to_sun_), 0.0) + diffuse_ * view);
  // Wind, radiation, and what flows on into the body.
  const double gives = 5.7 + 3.8 * 0.6 * air_.wind + 4 * 0.94 * kStefan * air * air * air + 5;
  return air + (gets - 0.94 * back_ * view) / gives;
}

double Outdoors::Sky(const Vec3 &way) const {
  const double mass = AirMass(way[2]);
  double light;
  if (SeesHeat(band_)) {
    const Glow &glow = GlowOf(band_);
    const double air = AirAt(0);
    const double share = 1 - std::exp(-thick_ * mass);
    light = share * glow.Radiance(air - 4) + (1 - share) * air_.clouds * glow.Radiance(air - 12);
    // Fog and rain reach a few hundred metres up.
    const double through = std::exp(-takes_ * 300 * std::min(mass, 40.0));
    light = light * through + (1 - through) * glow.Radiance(air);
  } else {
    light = sky_band_ / M_PI * std::sqrt(mass);
  }
  if (direct_ > 0 && Dot(way, to_sun_) > std::cos(0.00465)) light += in_band_ / 6.8e-5;
  return light;
}

double Outdoors::Reflected(const Skin &skin, const Vec3 &normal, const Vec3 &way, double sun, double sky, double z) const {
  double light = skin.reflects * in_band_ * sun * std::max(Dot(normal, to_sun_), 0.0) / M_PI;
  if (!SeesHeat(band_)) {
    // From the sky, and what the ground sends back up.
    const double up = (1 + normal[2]) / 2;
    const double below = 0.2 * (in_band_ * std::max(to_sun_[2], 0.0) + sky_band_) * (1 - up);
    return light + skin.reflects * (sky_band_ * up * Mix(0.15, 1, sky) + below * Mix(0.3, 1, sky)) / M_PI;
  }
  const double turn = 2 * Dot(way, normal);
  const Vec3 on{way[0] - turn * normal[0], way[1] - turn * normal[1], way[2] - turn * normal[2]};
  const double around = GlowOf(band_).Radiance(AirAt(z));
  // Rough surfaces see the sky as a whole, not a point of it.
  const double cold = sky > 0 && on[2] > 0 ? Sky({0, 0, std::max(on[2], 0.15)}) : around;
  return light + skin.reflects * Mix(around, cold, sky);
}

double Outdoors::Through(double range) const { return std::exp(-takes_ * range); }

}  // namespace robosim

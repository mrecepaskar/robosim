// The cameras for infrared light; the physics is in infrared.cpp.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <optional>
#include <random>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <tuple>

#include <gz/msgs/pointcloud_packed.pb.h>

#include "infrared.hpp"
#include "ray_camera.hpp"

namespace robosim {

bool IsInfrared(const sdf::Sensor &sensor) {
  const auto e = sensor.CameraSensor() ? sensor.CameraSensor()->Element() : nullptr;
  return e && e->HasElement("robosim:infrared");
}

namespace {

double Dot(const Vec3 &a, const Vec3 &b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double Mix(double a, double b, double t) { return a + (b - a) * t; }

using Colour = std::array<uint8_t, 3>;
struct Palette {
  const char *name;
  std::vector<Colour> steps;
};
const std::vector<Palette> &Palettes() {
  static const std::vector<Palette> all{
      {"white_hot", {{0, 0, 0}, {255, 255, 255}}},
      {"black_hot", {{255, 255, 255}, {0, 0, 0}}},
      {"ironbow", {{0, 0, 10}, {32, 0, 120}, {125, 0, 155}, {200, 30, 115}, {235, 95, 25}, {253, 165, 5}, {255, 228, 75}, {255, 255, 240}}},
      {"green", {{0, 8, 0}, {20, 130, 30}, {190, 255, 170}}}};
  return all;
}

// Smooths along rows and columns.
void Soften(std::vector<float> &light, uint32_t width, uint32_t height, double sigma) {
  const int reach = std::min(static_cast<int>(std::ceil(3 * sigma)), 12);
  if (sigma <= 0.05 || reach < 1) return;
  std::vector<float> weight;
  float all = 0;
  for (int i = -reach; i <= reach; ++i) weight.push_back(static_cast<float>(std::exp(-i * i / (2 * sigma * sigma)))), all += weight.back();
  for (float &w : weight) w /= all;
  std::vector<float> next(light.size());
  const auto run = [&](uint32_t lines, uint32_t length, size_t line, size_t step) {
    InParts(size_t{lines} * length, [&](size_t from, size_t to) {
      for (size_t i = from; i < to; ++i) {
        const size_t row = i / length;
        const int at = static_cast<int>(i % length);
        float sum = 0;
        for (int k = -reach; k <= reach; ++k) sum += weight[k + reach] * light[row * line + static_cast<size_t>(std::clamp(at + k, 0, static_cast<int>(length) - 1)) * step];
        next[row * line + at * step] = sum;
      }
    });
    light.swap(next);
  };
  run(height, width, width, 1);
  run(width, height, 1, width);
}

// What warm bodies, the sun and lamps look like to one of the four kinds.
struct InfraredCamera : RayCamera {
  Band band = Band::kLwir;
  // Settings; guarded by mutex.
  std::mutex mutex;
  const Palette *palette = &Palettes()[0];
  double netd = 0.05;      // K: the noise of a camera for heat
  double lamp = 0;         // metres that its own lamp reaches, NIR and SWIR
  double blur = 0.5;       // sigma, pixels
  bool automatic = true;
  double low = 0, high = 40;  // Celsius that are black and white
  const double usual_focal;
  bool wide;               // 16 bits
  double resolution;
  std::string name;
  std::shared_ptr<VideoTap> video;
  mutable gz::transport::Node::Publisher image, colored;
  double shown_low = 0, shown_high = 0;  // follow the scene slowly
  bool shown = false;
  uint64_t count = 0;
  double rate;
  std::vector<float> normal;
  struct Settings {
    Band band;
    double focal, netd, lamp, blur, low, high;
    bool automatic;
    const Palette *palette;
  };
  Settings own{};  // as the model says
  bool ready = false;
  const double given_resolution;
  Settings Now() const { return {band, focal, netd, lamp, blur, low, high, automatic, palette}; }
  static double UsualNoise(Band of) { return of == Band::kMwir ? 0.025 : 0.05; }  // MWIR is cooled

  // How the numbers of the plain picture are stored.
  void Store() {
    const auto format = spec_format;
    wide = SeesHeat(band) ? format != sdf::PixelFormatType::L_INT8 : format == sdf::PixelFormatType::L_INT16;
    resolution = given_resolution > 0 ? given_resolution : wide ? 0.01 : 3.0;
  }
  sdf::PixelFormatType spec_format;

  InfraredCamera(const RaySensorSpec &spec, const char *usual, const char *settings) : RayCamera(spec, usual), usual_focal(focal), rate(spec.sensor.UpdateRate() > 0 ? spec.sensor.UpdateRate() : 30), given_resolution(spec.resolution), spec_format(spec.sensor.CameraSensor()->PixelFormat()) {
    const sdf::Camera &lens = *spec.sensor.CameraSensor();
    const auto e = lens.Element()->FindElement(settings);
    std::vector<Word> words;
    for (size_t i = 0; e && i < e->GetAttributeCount(); ++i) {
      const auto a = e->GetAttribute(static_cast<unsigned>(i));
      if (a->GetKey() == "band") band = BandNamed(a->GetAsString());
      else words.push_back({a->GetKey(), a->GetAsString()});
    }
    netd = UsualNoise(band);
    name = PlainName(ShortName(spec.scope));
    InfraredCamera::Tell(words);
    Store(), own = Now(), ready = true;
    topic = base;
    if (!std::strcmp(settings, "robosim:infrared")) image = node.Advertise<gz::msgs::Image>(base), colored = node.Advertise<gz::msgs::Image>(base + "/colored");
    std::minstd_rand random(static_cast<uint32_t>(spec.id) + 1);
    std::normal_distribution<float> bell;
    normal.resize(1 << 16);
    for (float &v : normal) v = bell(random);
    if (spec.video) {
      video = spec.video->Tap(name, width, height, spec.sensor.UpdateRate(), spec.id);
      name = video->name;
      StreamAsAsked(lens, *spec.video, name);
    }
  }

  bool Wanted() const override { return image.HasConnections() || colored.HasConnections() || info.HasConnections() || (video && video->Wanted()); }
  std::string Name() const override { return name; }
  std::string topic;

  std::string Tell(const std::vector<Word> &words) override {
    std::lock_guard lock(mutex);
    Settings next = Now();
    auto &[band_next, focal_next, netd_next, lamp_next, blur_next, low_next, high_next, auto_next, palette_next] = next;
    for (const Word &w : words)
      if (w.key == "reset") next = own;
    // Another band is another detector: what belongs to the old one goes.
    for (const Word &w : words)
      if (w.key == "band" && BandNamed(w.text) != band_next) {
        if (netd_next == UsualNoise(band_next)) netd_next = UsualNoise(BandNamed(w.text));
        if (SeesHeat(band_next) != SeesHeat(BandNamed(w.text))) lamp_next = 0, auto_next = true;
        band_next = BandNamed(w.text);
      }
    for (const Word &w : words) {
      if (w.key == "reset" || w.key == "band") continue;
      if (w.key == "fov") focal_next = width / (2 * std::tan(w.Number(0.1, 174) * M_PI / 360));
      else if (w.key == "zoom") focal_next = usual_focal * w.Number(0.05, 1000);
      else if (w.key == "netd") netd_next = w.Number(0, 10);
      else if (w.key == "blur") blur_next = w.Number(0, 4);
      else if (w.key == "low") low_next = w.Number(-273, 2200), auto_next = false;
      else if (w.key == "high") high_next = w.Number(-273, 2200), auto_next = false;
      else if (w.key == "gain") {
        if (w.text != "auto" && w.text != "manual") throw std::runtime_error("gain is auto or manual");
        auto_next = w.text == "auto";
      } else if (w.key == "lamp") {
        lamp_next = w.Number(0, 10000);
        if (lamp_next > 0 && SeesHeat(band_next)) throw std::runtime_error("only NIR and SWIR cameras have a lamp");
      } else if (w.key == "palette") {
        palette_next = nullptr;
        std::string all;
        for (const Palette &p : Palettes()) {
          if (w.text == p.name) palette_next = &p;
          all += std::string(" ") + p.name;
        }
        if (!palette_next) throw std::runtime_error("there is no palette " + w.text + "; there are:" + all);
      } else throw std::runtime_error("an infrared camera has no setting " + w.key);
    }
    if (!auto_next && !(low_next < high_next)) throw std::runtime_error("low is below high");
    if (band != band_next) shown = false, shown_low = shown_high = 0;
    band = band_next, focal = focal_next, netd = netd_next, lamp = lamp_next, blur = blur_next, low = low_next, high = high_next, automatic = auto_next, palette = palette_next;
    if (ready) Store();
    std::ostringstream out;
    out << "camera=" << Quoted(name) << " size=" << width << 'x' << height << " rate=" << rate << " band=" << NameOf(band) << " topic=" << Quoted(topic) << " fov=" << 2 * std::atan(width / (2 * focal)) * 180 / M_PI
        << " palette=" << palette->name << " gain=" << (automatic ? "auto" : "manual") ;
    if (!automatic) out << " low=" << low << " high=" << high;
    else if (SeesHeat(band) && shown_high > shown_low) out << " low=" << shown_low - 273.15 << " high=" << shown_high - 273.15;  // of the last picture
    out << " blur=" << blur;
    if (SeesHeat(band)) out << " netd=" << netd;
    else out << " lamp=" << lamp;
    return out.str();
  }

  struct Lamp {
    const rs_light *light;
    Vec3 at, way;
  };

  // The radiance of one pixel.
  double See(const RayView &view, const Outdoors &out, const std::vector<Lamp> &lamps, const Vec3 &from, const Vec3 &way, double least, double most, uint64_t chance) const {
    Surface hit;
    const bool found = view.scene.Look(from, way, least, most, (SeesHeat(band) ? 4 : 1.2) / focal, hit);  // heat spreads out within things
    double range = found ? hit.range : INFINITY, light;
    // Smoke is thinner than the waves of heat are long.
    if (view.smoke && !SeesHeat(band) && !view.smoke->Empty() && (band == Band::kNir || chance & 1)) {
      const double puff = view.smoke->Cast(from, way, least, std::isfinite(range) ? range : most, chance >> 1);
      if (puff < std::min(range, most)) return out.Haze() * 1.5 * out.Through(puff);
    }
    if (!found) {
      if (way[2] > 0) return out.Sky(way);
      light = SeesHeat(band) ? GlowOf(band).Radiance(out.AirAt(0)) : out.Haze();  // the far edge of the world
      return light;
    }
    Vec3 at;
    for (int k = 0; k < 3; ++k) at[k] = from[k] + range * way[k] + 2e-3 * hit.normal[k] - 1e-3 * way[k];
    const Mark &mark = view.marks.Of(hit.visual);
    const double up = std::clamp((hit.normal[2] - 0.5) * 4, 0.0, 1.0);
    // Is the sky open above? A wall looks past its own eaves.
    const Vec3 lean{hit.normal[0] * 0.5, hit.normal[1] * 0.5, 1 - 0.5 * std::min(std::fabs(hit.normal[2]), 0.9)};
    const double tall = std::sqrt(Dot(lean, lean));
    const double sky = hit.normal[2] < -0.7 ? 0 : view.scene.Blocked(at, {lean[0] / tall, lean[1] / tall, lean[2] / tall}, 200) ? 0 : 1;
    const Skin skin = SkinOf(band, hit.colour, hit.metallic, view.air.wet * (0.3 + 0.7 * up) * sky, view.air.cover * up * sky);
    double sun = 0;
    if (out.SunUp() && Dot(hit.normal, out.ToSun()) > 0) sun = view.scene.Blocked(at, out.ToSun(), 2000) ? 0 : 1;
    light = out.Reflected(skin, hit.normal, way, sun, sky, at[2]);
    if (SeesHeat(band)) {
      double kelvin;
      if (!mark.heat.empty() && mark.hottest > mark.coldest) {
        const auto c = view.scene.PictureAt(mark.heat, hit.u, hit.v);
        kelvin = mark.coldest + (mark.hottest - mark.coldest) * c;
      } else if (mark.temperature > 0) kelvin = mark.temperature;
      else if (mark.person) {
        // Bare skin is warmer than clothes.
        const double bare = std::clamp((hit.colour[0] - 1.3 * hit.colour[1]) / (hit.colour[0] + 0.02) * 6, 0.0, 1.0) * std::clamp((hit.colour[0] - 0.15) * 6, 0.0, 1.0);
        kelvin = Mix(Mix(out.Surface(skin, hit.normal, at[2], sun, sky), 306, 0.45), 306, bare);
      } else {
        kelvin = out.Surface(skin, hit.normal, at[2], sun, sky);
        if (view.air.cover > 0 && up * sky > 0) kelvin = Mix(kelvin, std::min(kelvin, 273.15), std::min(view.air.cover * up, 1.0));
        if (view.air.warm)
          if (const auto work = view.air.warm->find(hit.visual); work != view.air.warm->end()) kelvin += work->second;
      }
      light += (1 - skin.reflects) * GlowOf(band).Radiance(kelvin);
    } else {
      if (lamp > 0) {
        const double facing = std::max(-Dot(hit.normal, way), 0.0), far = lamp / std::max(range, 0.3);
        light += 0.02 * skin.reflects * facing * far * far;
      }
      for (const Lamp &l : lamps) {
        Vec3 to;
        for (int k = 0; k < 3; ++k) to[k] = l.at[k] - at[k];
        const double d = std::sqrt(Dot(to, to));
        if (d > l.light->range || d < 1e-3) continue;
        for (double &v : to) v /= d;
        const double facing = Dot(hit.normal, to);
        if (facing <= 0) continue;
        double share = std::pow(1 - d / l.light->range, 2) / (1 + d * d);
        if (l.light->type == RS_LIGHT_SPOT) {
          const double off = std::acos(std::clamp(-Dot(to, l.way), -1.0, 1.0)), in = l.light->inner_angle / 2, edge = std::max(l.light->outer_angle / 2, in + 1e-3);
          share *= std::clamp((edge - off) / (edge - in), 0.0, 1.0);
        }
        if (share < 1e-6 || view.scene.Blocked(at, to, d - 0.05)) continue;
        light += 20 * share * l.light->intensity * (l.light->diffuse[0] + l.light->diffuse[1] + l.light->diffuse[2]) / 3 * skin.reflects * facing;
      }
    }
    const double through = out.Through(range);
    return light * through + (1 - through) * (SeesHeat(band) ? GlowOf(band).Radiance(out.AirAt((from[2] + at[2]) / 2)) : out.Haze());
  }

  void Scan(const RayView &view, const rs_pose &pose) override {
    std::lock_guard lock(mutex);
    view.scene.ReadColours(view.marks.grounds);
    const Outdoors out(band, view.air, view.marks.temperature);
    std::vector<Lamp> lamps;
    if (!SeesHeat(band))
      for (const rs_light &l : view.marks.lights) {
        if (l.type == RS_LIGHT_DIRECTIONAL || !l.on || l.intensity <= 0) continue;
        for (const auto &p : view.poses)
          if (p.id == l.id) {
            lamps.push_back({&l, {p.pose.p[0], p.pose.p[1], p.pose.p[2]}, Rotate(RotationOf(p.pose.q), {l.direction[0], l.direction[1], l.direction[2]})});
            break;
          }
      }
    const Vec3 origin{pose.p[0], pose.p[1], pose.p[2]};
    const auto rotation = RotationOf(pose.q);
    std::vector<float> light(size_t{width} * height);
    // Rows are taken one after the other, since some cost much more than others.
    std::atomic<uint32_t> next{0};
    const auto rows = [&] {
      for (uint32_t j; (j = next++) < height;)
        for (uint32_t i = 0; i < width; ++i) {
          const double y = (width / 2.0 - (i + 0.5)) / focal, z = (height / 2.0 - (j + 0.5)) / focal, length = std::sqrt(1 + y * y + z * z);
          uint64_t x = (static_cast<uint64_t>(view.time) * 31 + (uint64_t{j} << 32 | i) + 1) * 0x9e3779b97f4a7c15u;
          x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9u, x ^= x >> 31;
          light[size_t{j} * width + i] = static_cast<float>(See(view, out, lamps, origin, Rotate(rotation, {1 / length, y / length, z / length}), near * length, far * length, x));
        }
    };
    std::vector<std::thread> others;
    if (light.size() > 10000)
      for (unsigned t = 1; t < std::clamp(std::thread::hardware_concurrency() * 2 / 3, 1u, 16u); ++t) others.emplace_back(rows);
    rows();
    for (auto &t : others) t.join();
    Soften(light, width, height, blur);
    ++count;
    Show(light, view.time);
    PublishInfo(view.time);
  }

  // What becomes of the radiances, W/(m2 sr).
  virtual void Show(std::vector<float> &light, int64_t time) {
    if (SeesHeat(band)) ShowHeat(light, time);
    else ShowLight(light, time);
  }

  float Noise(size_t pixel) const { return normal[(pixel * 40503u + pixel / 65536 * 977 + count * 30011u) & 65535]; }

  // The values between which most pixels lie.
  static std::pair<double, double> Span(const std::vector<float> &values, double from, double to) {
    std::vector<float> some;
    for (size_t i = 0; i < values.size(); i += std::max<size_t>(values.size() / 20000, 1)) some.push_back(values[i]);
    const auto at = [&](double share) {
      const auto k = some.begin() + static_cast<std::ptrdiff_t>(share * static_cast<double>(some.size() - 1));
      std::nth_element(some.begin(), k, some.end());
      return static_cast<double>(*k);
    };
    const double a = at(from);
    return {a, at(to)};
  }
  void Follow(double to_low, double to_high) {
    const double share = shown ? 1 - std::exp(-1 / (rate * 0.4)) : 1;
    shown_low += (to_low - shown_low) * share, shown_high += (to_high - shown_high) * share, shown = true;
  }

  void ShowHeat(std::vector<float> &light, int64_t time) {
    const Glow &glow = GlowOf(band);
    InParts(light.size(), [&](size_t from, size_t to) {
      for (size_t i = from; i < to; ++i) light[i] = static_cast<float>(std::max(glow.Kelvin(light[i]) + netd * Noise(i), 0.0));
    });
    if (image.HasConnections()) {
      std::string data(light.size() * (wide ? 2 : 1), '\0');
      for (size_t i = 0; i < light.size(); ++i) {
        const auto value = static_cast<uint16_t>(std::clamp(std::round(light[i] / resolution), 0.0, wide ? 65535.0 : 255.0));
        if (wide) std::memcpy(&data[2 * i], &value, 2);
        else data[i] = static_cast<char>(value);
      }
      PublishImage(image, data, wide ? gz::msgs::PixelFormatType::L_INT16 : gz::msgs::PixelFormatType::L_INT8, time);
    }
    auto [least, most] = Span(light, 0.01, 0.995);
    // The noise of an even scene is not blown up to the whole range.
    if (most - least < 5) least = (least + most) / 2 - 2.5, most = least + 5;
    Follow(least, most);
    if (automatic) Paint(light, shown_low, shown_high, 1, time);
    else Paint(light, low + 273.15, high + 273.15, 1, time);
  }

  void ShowLight(std::vector<float> &light, int64_t time) {
    const double bright = std::max(Span(light, 0, 0.97).second, 1e-7);
    // A longer exposure and more gain in the dark. Full sun on something white fills a pixel in 1/2000 s or so.
    Follow(0, std::max(bright / 0.8, 2e-5));
    const double full = automatic ? shown_high : high / 100 * 80;  // manual: percent of a white thing in full sun
    const double times = std::clamp(80 / full, 1.0, std::max(2000 / rate, 1.0));
    InParts(light.size(), [&](size_t from, size_t to) {
      for (size_t i = from; i < to; ++i) {
        const double electrons = light[i] / 80 * times * 30000;
        light[i] = static_cast<float>(std::max((electrons + std::sqrt(std::max(electrons, 0.0) + 15 * 15) * Noise(i)) / (30000 * times) * 80, 0.0));
      }
    });
    if (image.HasConnections()) {
      std::string data(light.size() * (wide ? 2 : 1), '\0');
      for (size_t i = 0; i < light.size(); ++i) {
        const double share = std::min(light[i] / full, 1.0);
        if (wide) {
          const auto value = static_cast<uint16_t>(share * 65535);
          std::memcpy(&data[2 * i], &value, 2);
        } else data[i] = static_cast<char>(static_cast<uint8_t>(std::pow(share, 1 / 2.2) * 255 + 0.5));
      }
      PublishImage(image, data, wide ? gz::msgs::PixelFormatType::L_INT16 : gz::msgs::PixelFormatType::L_INT8, time);
    }
    Paint(light, 0, full, 1 / 2.2, time);
  }

  void Paint(const std::vector<float> &values, double least, double most, double power, int64_t time) const {
    const bool filmed = video && video->Wanted();
    if (!filmed && !colored.HasConnections()) return;
    Colour table[1024];
    for (int i = 0; i < 1024; ++i) {
      const double at = std::pow(i / 1023.0, power) * static_cast<double>(palette->steps.size() - 1);
      const auto k = std::min(static_cast<size_t>(at), palette->steps.size() - 2);
      for (int c = 0; c < 3; ++c) table[i][c] = static_cast<uint8_t>(Mix(palette->steps[k][c], palette->steps[k + 1][c], at - static_cast<double>(k)) + 0.5);
    }
    std::string data(values.size() * 3, '\0');
    for (size_t i = 0; i < values.size(); ++i) {
      const auto &c = table[static_cast<int>(std::clamp((values[i] - least) / (most - least), 0.0, 1.0) * 1023)];
      std::memcpy(&data[3 * i], c.data(), 3);
    }
    if (filmed) video->Frame(time, reinterpret_cast<const uint8_t *>(data.data()));
    if (colored.HasConnections()) PublishImage(colored, data, gz::msgs::PixelFormatType::RGB_INT8, time);
  }
};

// An event camera (DVS): no pictures, but for every pixel the moments when the logarithm of its light has changed by a threshold
// (after Rebecq and others, "ESIM", 2018). Between two looks the light is taken to change evenly, so looks must follow so quickly that
// nothing moves much more than a pixel in between.
struct EventCamera : InfraredCamera {
  double threshold = 0.2, spread = 0.03, noise = 0.1;  // of the logarithm; its deviation from pixel to pixel; events a second and pixel without any cause
  double refractory = 0;                               // seconds that a pixel rests after an event
  std::vector<float> level, last, own;                 // the logarithm at its last event; at the last look; the deviation of its threshold
  std::vector<int64_t> fired;
  std::optional<std::tuple<double, double, double, double>> began;  // as the model says
  int64_t before = -1, drawn = -1;
  std::vector<int8_t> drawing;  // the events since the last picture of them
  std::mt19937_64 random;
  mutable gz::transport::Node::Publisher events, picture;
  struct Event {
    uint16_t x, y;
    uint32_t t;  // nanoseconds after the time in the header
    int8_t polarity;
    int8_t rest[3];
  };
  static_assert(sizeof(Event) == 12);

  static RaySensorSpec Eyes(const RaySensorSpec &spec) {
    RaySensorSpec out = spec;
    const auto e = spec.sensor.Element();
    if (!e || !e->HasElement("camera")) throw std::runtime_error("an event camera needs the element camera");
    sdf::Camera lens;
    if (const auto errors = lens.Load(e->GetElement("camera")); !errors.empty()) throw std::runtime_error(errors.front().Message());
    out.sensor.SetType(sdf::SensorType::CAMERA);
    out.sensor.SetCameraSensor(lens);
    if (!(out.sensor.UpdateRate() > 0)) out.sensor.SetUpdateRate(200);
    return out;
  }

  explicit EventCamera(const RaySensorSpec &spec) : EventCamera(Eyes(spec), 0) {}
  EventCamera(const RaySensorSpec &spec, int) : InfraredCamera(spec, "/events", "robosim:none"), random(spec.id) {
    band = Band::kVisible, blur = 0.4;
    std::vector<Word> words;
    if (const auto e = spec.sensor.CameraSensor()->Element()->FindElement("robosim:events"))
      for (size_t i = 0; i < e->GetAttributeCount(); ++i) words.push_back({e->GetAttribute(static_cast<unsigned>(i))->GetKey(), e->GetAttribute(static_cast<unsigned>(i))->GetAsString()});
    Tell(words);
    events = node.Advertise<gz::msgs::PointCloudPacked>(base);
    picture = node.Advertise<gz::msgs::Image>(base + "/image");
    std::normal_distribution<float> bell;
    own.resize(size_t{width} * height);
    for (float &v : own) v = bell(random);
    drawing.assign(own.size(), 0);
  }

  bool Wanted() const override { return events.HasConnections() || picture.HasConnections() || info.HasConnections() || (video && video->Wanted()); }

  std::string Tell(const std::vector<Word> &words) override {
    std::vector<Word> rest;
    double t = threshold, s = spread, n = noise, r = refractory;
    for (const Word &w : words)
      if (w.key == "reset" && began) std::tie(t, s, n, r) = *began;
    for (const Word &w : words) {
      if (w.key == "threshold") t = w.Number(0.01, 10);
      else if (w.key == "threshold_noise") s = w.Number(0, 1);
      else if (w.key == "noise") n = w.Number(0, 1000);
      else if (w.key == "refractory") r = w.Number(0, 1);
      else if (w.key == "fov" || w.key == "zoom" || w.key == "blur" || w.key == "reset") rest.push_back(w);
      else throw std::runtime_error("an event camera has no setting " + w.key + "; it has threshold threshold_noise refractory noise fov zoom blur");
    }
    InfraredCamera::Tell(rest);
    std::lock_guard lock(mutex);
    threshold = t, spread = s, noise = n, refractory = r;
    if (!began) began = {t, s, n, r};
    std::ostringstream out;
    out << "camera=" << Quoted(name) << " size=" << width << 'x' << height << " rate=" << rate << " kind=events topic=" << Quoted(topic) << " fov=" << 2 * std::atan(width / (2 * focal)) * 180 / M_PI
        << " threshold=" << threshold << " threshold_noise=" << spread << " refractory=" << refractory << " noise=" << noise << " blur=" << blur;
    return out.str();
  }

  void Show(std::vector<float> &light, int64_t time) override {
    // A pixel does not see less than the light of a full moon makes; that keeps the logarithm in hand.
    for (float &v : light) v = std::log(v + 1e-4f);
    const bool begins = before < 0 || time <= before || time - before > 500'000'000;
    if (begins) level = light, last = light, fired.assign(light.size(), -1);
    std::vector<Event> all;
    const int64_t passed = time - before;
    if (!begins) {
      std::mutex together;
      InParts(light.size(), [&](size_t from, size_t to) {
        std::vector<Event> mine;
        for (size_t i = from; i < to; ++i) {
          const float a = last[i], b = light[i];
          if (a == b) continue;
          const int8_t way = b > a ? 1 : -1;
          const float step = static_cast<float>(std::max(threshold * (1 + spread / threshold * own[i]), 0.01)) * static_cast<float>(way);
          for (float next = level[i] + step; way > 0 ? next <= b : next >= b; next += step) {
            // Where on the way from a to b; a change of direction may already lie behind.
            const float share = std::clamp((next - a) / (b - a), 0.0f, 1.0f);
            const auto t = static_cast<int64_t>(static_cast<double>(share) * static_cast<double>(passed));
            level[i] = next;
            if (fired[i] >= 0 && static_cast<double>(before + t - fired[i]) < refractory * 1e9) continue;
            fired[i] = before + t;
            mine.push_back({static_cast<uint16_t>(i % width), static_cast<uint16_t>(i / width), static_cast<uint32_t>(t), way, {}});
          }
        }
        std::lock_guard lock(together);
        all.insert(all.end(), mine.begin(), mine.end());
      });
      if (noise > 0) {
        std::poisson_distribution<int> many(noise * static_cast<double>(light.size()) * static_cast<double>(passed) * 1e-9);
        for (int k = many(random); k > 0; --k) {
          const uint64_t r = random(), i = r % light.size();
          all.push_back({static_cast<uint16_t>(i % width), static_cast<uint16_t>(i / width), static_cast<uint32_t>((r >> 32) * static_cast<uint64_t>(passed) >> 32), static_cast<int8_t>(random() & 1 ? 1 : -1), {}});
        }
      }
      std::sort(all.begin(), all.end(), [](const Event &a, const Event &b) { return a.t != b.t ? a.t < b.t : a.y != b.y ? a.y < b.y : a.x < b.x; });
      last = light;
    }
    const int64_t since = before;
    before = time;
    if (begins) return;
    if (events.HasConnections()) {
      using Field = gz::msgs::PointCloudPacked::Field;
      gz::msgs::PointCloudPacked m;
      SetTime(m.mutable_header(), since);
      SetField(m.mutable_header(), "frame_id", frame);
      const auto field = [&](const char *called, uint32_t offset, Field::DataType type) {
        auto *f = m.add_field();
        f->set_name(called), f->set_offset(offset), f->set_datatype(type), f->set_count(1);
      };
      field("x", 0, Field::UINT16), field("y", 2, Field::UINT16), field("t", 4, Field::UINT32), field("polarity", 8, Field::INT8);
      m.set_width(static_cast<uint32_t>(all.size())), m.set_height(1), m.set_point_step(sizeof(Event)), m.set_row_step(static_cast<uint32_t>(all.size() * sizeof(Event))), m.set_is_dense(true);
      m.set_data(all.data(), all.size() * sizeof(Event));
      events.Publish(m);
    }
    for (const Event &e : all) drawing[size_t{e.y} * width + e.x] = e.polarity;
    if (time - drawn < 33'000'000 && time > drawn) return;
    drawn = time;
    const bool filmed = video && video->Wanted();
    if (filmed || picture.HasConnections()) {
      std::string data(drawing.size() * 3, '\0');
      for (size_t i = 0; i < drawing.size(); ++i) {
        const Colour c = drawing[i] > 0 ? Colour{90, 170, 255} : drawing[i] < 0 ? Colour{255, 90, 60} : Colour{18, 18, 22};
        std::memcpy(&data[3 * i], c.data(), 3);
      }
      if (filmed) video->Frame(time, reinterpret_cast<const uint8_t *>(data.data()));
      if (picture.HasConnections()) PublishImage(picture, data, gz::msgs::PixelFormatType::RGB_INT8, time);
    }
    std::fill(drawing.begin(), drawing.end(), int8_t{0});
  }
};

}  // namespace

std::shared_ptr<RaySensor> MakeInfraredCamera(const RaySensorSpec &spec) { return std::make_shared<InfraredCamera>(spec, "/image", "robosim:infrared"); }
std::shared_ptr<RaySensor> MakeEventCamera(const RaySensorSpec &spec) { return std::make_shared<EventCamera>(spec); }

}  // namespace robosim

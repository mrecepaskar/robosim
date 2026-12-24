// The sounds against physics: the tone of a propeller, how it falls with distance, how it changes when it flies past, when it comes.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <vector>

#include "../src/sound.hpp"

#define CHECK(ok) \
  do { if (!(ok)) { std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #ok); std::exit(1); } } while (0)
using namespace robosim;

namespace {
constexpr size_t kPiece = 480;
double Level(const std::vector<float> &x, size_t from, size_t to) {
  double sum = 0;
  for (size_t i = from; i < to; ++i) sum += double{x[i]} * x[i];
  return 10 * std::log10(sum / static_cast<double>(to - from) / 4e-10 + 1e-9);
}
// How strong one frequency is.
double Tone(const std::vector<float> &x, size_t from, size_t to, double hertz) {
  double a = 0, b = 0;
  for (size_t i = from; i < to; ++i) {
    const double w = 0.5 - 0.5 * std::cos(2 * M_PI * static_cast<double>(i - from) / static_cast<double>(to - from));
    a += w * x[i] * std::cos(2 * M_PI * hertz * static_cast<double>(i) / kSoundRate), b += w * x[i] * std::sin(2 * M_PI * hertz * static_cast<double>(i) / kSoundRate);
  }
  return std::hypot(a, b);
}
double Loudest(const std::vector<float> &x, size_t from, size_t to, double low, double high, double step = 0.5) {
  double best = 0, at = 0;
  for (double f = low; f <= high; f += step)
    if (const double t = Tone(x, from, to, f); t > best) best = t, at = f;
  return at;
}
template <typename F>
std::vector<float> Listen(double seconds, Point ear, F &&sources, Weathering weather = {}, bool storm = false) {
  SoundField field;
  Ear e;
  e.at = ear;
  std::vector<float> all;
  for (double t = 0; t < seconds; t += kPiece / kSoundRate) {
    float piece[kPiece];
    if (storm) weather.time = t;
    field.Run(sources(t), kPiece, false);
    field.Hear(e, weather, piece, kPiece);
    all.insert(all.end(), piece, piece + kPiece);
  }
  return all;
}
SoundSource Rotor(double speed, Point at = {}) {
  SoundSource s;
  s.key = 1, s.speed = speed, s.size = 0.254, s.at = at;
  return s;
}
void Save(const char *name, const std::vector<float> &x, double gain) {
  std::ofstream out(name, std::ios::binary);
  const auto u32 = [&](uint32_t v) { out.write(reinterpret_cast<char *>(&v), 4); };
  const auto u16 = [&](uint16_t v) { out.write(reinterpret_cast<char *>(&v), 2); };
  out << "RIFF", u32(static_cast<uint32_t>(36 + 2 * x.size())), out << "WAVEfmt ", u32(16), u16(1), u16(1), u32(48000), u32(96000), u16(2), u16(16), out << "data", u32(static_cast<uint32_t>(2 * x.size()));
  for (const float v : x) u16(static_cast<uint16_t>(static_cast<int16_t>(std::clamp(std::tanh(v * gain), -1.0, 1.0) * 32000)));
}
}  // namespace

int main(int argc, char **argv) {
  CHECK(argc == 2);
  const std::string folder = std::string(argv[1]) + "/";
  // Two blades at 600 rad/s pass 191 times a second.
  const auto near = Listen(1, {1, 0, 0}, [](double) { return std::vector{Rotor(600)}; });
  const double tone = Loudest(near, 12000, 48000, 60, 1200), level = Level(near, 12000, 48000);
  std::printf("rotor: %.1f Hz (190.99), %.1f dB at 1 m (%.1f)\n", tone, level, RotorLevel(600, 0.254));
  CHECK(std::fabs(tone - 190.99) < 0.6 && std::fabs(level - RotorLevel(600, 0.254)) < 3);
  CHECK(std::fabs(RotorSize(8.54858e-06) - 0.254) < 0.03);  // of the x500, whose propellers have 10 inches
  const auto far = Listen(1, {10, 0, 0}, [](double) { return std::vector{Rotor(600)}; });
  std::printf("ten times as far: %.1f dB less (20)\n", level - Level(far, 12000, 48000));
  CHECK(std::fabs(level - Level(far, 12000, 48000) - 20) < 1.5);
  const auto slow = Listen(1, {1, 0, 0}, [](double) { return std::vector{Rotor(300)}; });
  std::printf("half the speed: %.1f dB less, %.1f Hz\n", level - Level(slow, 12000, 48000), Loudest(slow, 12000, 48000, 60, 1200));
  CHECK(level - Level(slow, 12000, 48000) > 10 && std::fabs(Loudest(slow, 12000, 48000, 60, 1200) - 95.49) < 0.6);

  // Past the ear at 40 m/s: higher before, lower after, by 340 / (340 -+ 40).
  const auto past = Listen(6, {0, 5, 0}, [](double t) { return std::vector{Rotor(600, {40 * (t - 3), 0, 0})}; });
  const double comes = Loudest(past, 24000, 48000, 150, 260), goes = Loudest(past, 240000, 264000, 150, 260);
  std::printf("flies past: %.1f Hz (%.1f), then %.1f Hz (%.1f)\n", comes, 190.99 * 340 / 300, goes, 190.99 * 340 / 380);
  CHECK(std::fabs(comes - 190.99 * 340 / 300) < 2 && std::fabs(goes - 190.99 * 340 / 380) < 2);

  // A crash 170 m away is heard half a second later, and by the farther ear later still.
  const auto crash = [](double t) {
    SoundSource s;
    s.key = 5, s.kind = SoundSource::kThud, s.size = 2, s.level = 100, s.strikes = t >= 0.2 ? 1 : 0;
    return std::vector{s};
  };
  const auto arrival = [&](double x) {
    const auto heard = Listen(1.2, {x, 0, 0}, crash);
    const float most = *std::max_element(heard.begin(), heard.end());
    return static_cast<double>(std::find_if(heard.begin(), heard.end(), [&](float v) { return std::fabs(v) > most * 0.05f; }) - heard.begin()) / kSoundRate;
  };
  const double one = arrival(170), two = arrival(173.4);
  std::printf("crash at 0.2 s heard after %.4f s (0.5), 3.4 m farther %.2f ms later (10)\n", one - 0.2, (two - one) * 1000);
  CHECK(std::fabs(one - 0.7) < 0.012 && std::fabs(two - one - 0.01) < 0.0005);

  // Vehicles: louder when faster; standing robots with electric motors are silent.
  const auto car = [](double speed) {
    return Level(Listen(1, {7.5, 0, 0}, [&](double) {
      SoundSource s;
      s.key = 2, s.kind = SoundSource::kEngine, s.speed = speed, s.load = 0.3;
      return std::vector{s};
    }), 12000, 48000);
  };
  std::printf("car at 7.5 m: %.0f dB standing, %.0f at 30 km/h, %.0f at 50 km/h, %.0f at 100 km/h\n", car(0), car(8.3), car(13.9), car(27.8));
  CHECK(car(0) > 40 && car(0) < 60 && car(8.3) > car(0) + 3 && car(13.9) > 60 && car(13.9) < 76 && car(27.8) > car(13.9) + 4);
  bool loud = true;
  for (const auto kind : {SoundSource::kMotor, SoundSource::kFan, SoundSource::kHum, SoundSource::kSiren, SoundSource::kBeep}) {
    SoundSource s;
    s.key = 3, s.kind = kind;
    if (kind == SoundSource::kMotor) CHECK(Level(Listen(0.5, {1, 0, 0}, [&](double) { return std::vector{s}; }), 4800, 24000) < 1);
    else s.level = 80;
    s.speed = 1;
    const auto x = Listen(3, {1, 0, 0}, [&](double) { return std::vector{s}; });
    std::printf("%s: %.0f dB at 1 m\n", NameOf(kind), Level(x, 48000, 144000));
    loud &= std::fabs(Level(x, 48000, 144000) - (kind == SoundSource::kMotor ? 48 : 80)) < 4;
    Save((folder + NameOf(kind) + ".wav").c_str(), x, 5);
  }

  CHECK(loud);

  // Weather.
  const auto none = [](double) { return std::vector<SoundSource>{}; };
  const auto weather = [&](double rain, double wind) { return Level(Listen(3, {}, none, {rain, wind, 0, false}), 96000, 144000); };
  std::printf("rain of 2, 10, 50 mm/h: %.0f %.0f %.0f dB; wind of 5, 10, 20 m/s: %.0f %.0f %.0f dB\n", weather(2, 0), weather(10, 0), weather(50, 0), weather(0, 5), weather(0, 10), weather(0, 20));
  CHECK(weather(0, 0) < 0.1 && weather(2, 0) > 40 && weather(50, 0) > weather(10, 0) + 6 && weather(50, 0) < 75);
  CHECK(weather(0, 5) > 35 && weather(0, 20) > weather(0, 10) + 8 && weather(0, 20) < 90);
  Save((folder + "rain.wav").c_str(), Listen(5, {}, none, {20, 0, 0, false}), 8);
  Save((folder + "wind.wav").c_str(), Listen(5, {}, none, {0, 12, 0, false}), 5);

  // Thunder: seconds after the flash, by the distance.
  int flashes = 0;
  for (double t = 0; t < 600; t += 1)
    if (const auto l = LastLightning(t); l.any && l.age < 1) ++flashes;
  std::printf("%d flashes in 10 minutes\n", flashes);
  CHECK(flashes > 25 && flashes < 55);
  const auto thunder = Listen(60, {}, none, {0, 0, 0, true}, true);
  double start = -1;
  for (size_t i = 0; i + 4800 < thunder.size() && start < 0; i += 480)
    if (Level(thunder, i, i + 480) > 40) start = static_cast<double>(i) / kSoundRate;
  const auto first = [&] {
    double best = 1e9;
    for (double t = 0; t < 60; t += 0.01)
      if (const auto l = LastLightning(t); l.any) best = std::min(best, t - l.age + std::sqrt(l.at[0] * l.at[0] + l.at[1] * l.at[1] + l.at[2] * l.at[2]) / 340);
    return best;
  }();
  std::printf("first thunder at %.2f s (%.2f)\n", start, first);
  CHECK(std::fabs(start - first) < 0.3);
  Save((folder + "thunder.wav").c_str(), thunder, 3);

  // A drone that starts, climbs and flies away.
  const auto flight = Listen(8, {3, 0, 0}, [](double t) {
    std::vector<SoundSource> all;
    const double speed = t < 1.5 ? 450 * t / 1.5 : t < 3 ? 650 + 60 * std::sin(t * 9) : 620;
    for (int i = 0; i < 4; ++i) {
      all.push_back(Rotor(speed * (1 + 0.013 * i), {(i & 1 ? 0.17 : -0.17) + std::max(t - 4, 0.0) * 6, i & 2 ? 0.17 : -0.17, std::clamp((t - 1.5) * 1.5, 0.0, 3.0)}));
      all.back().key = 10 + static_cast<uint64_t>(i);
    }
    return all;
  });
  Save((folder + "drone.wav").c_str(), flight, 5);

  const auto read = ReadWav(folder + "drone.wav");
  CHECK(read->rate == 48000 && read->samples.size() == flight.size());
  bool refused = false;
  try { ReadWav(argv[0]); } catch (const std::exception &) { refused = true; }
  CHECK(refused);
  std::printf("ok\n");
}

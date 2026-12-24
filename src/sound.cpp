#include "sound.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <stdexcept>

namespace robosim {
namespace {
constexpr double kSpeed = 340;       // m/s, of sound
constexpr double kQuiet = 20e-6;     // Pa, 0 dB
constexpr double kTurn = 2 * M_PI;

double Pascal(double decibel) { return decibel <= 0 ? 0 : kQuiet * std::pow(10, decibel / 20) * std::sqrt(2.0); }  // peak of a tone

uint64_t Mixed(uint64_t x) {
  x += 0x9e3779b97f4a7c15u;
  x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9u, x = (x ^ (x >> 27)) * 0x94d049bb133111ebu;
  return x ^ (x >> 31);
}
double Share(uint64_t x) { return static_cast<double>(x >> 11) * 0x1p-53; }
double Noise(uint64_t &state) {  // -1 to 1
  state ^= state << 13, state ^= state >> 7, state ^= state << 17;
  return static_cast<double>(static_cast<int64_t>(state)) * 0x1p-63;
}
/// Lets through what lies around a frequency (state variable filter); returns the band.
double Band(double in, double hertz, double q, double &low, double &band) {
  const double f = 2 * std::sin(M_PI * std::min(hertz, 7000.0) / kSoundRate);
  low += f * band;
  const double high = in - low - q * band;
  band += f * high;
  return band;
}
double Softly(double in, double hertz, double &state) { return state += (in - state) * (1 - std::exp(-kTurn * hertz / kSoundRate)); }
double Length(const Point &a) { return std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }

constexpr const char *kNames[] = {"rotor", "engine", "motor", "fan", "hum", "siren", "beep", "file", "thud"};

/// Turns of the engine a minute at a speed, with six gears.
double Turns(double speed) {
  constexpr double kTop[] = {4, 8, 13, 19, 27, 60};
  for (const double top : kTop)
    if (speed < top) return std::max(850.0, 3300 * speed / top);
  return 3300;
}
}  // namespace

SoundSource::Kind SoundNamed(const std::string &name) {
  std::string all;
  for (int i = 0; i <= SoundSource::kFile; ++i) {
    if (name == kNames[i]) return static_cast<SoundSource::Kind>(i);
    all += std::string(" ") + kNames[i];
  }
  throw std::runtime_error("there is no sound " + name + "; there are:" + all);
}
const char *NameOf(SoundSource::Kind kind) { return kNames[kind]; }

double RotorSize(double k) { return std::clamp(std::pow(std::max(k, 0.0) * 4 * M_PI * M_PI / (0.1 * 1.225), 0.25), 0.03, 15.0); }

double RotorLevel(double speed, double diameter) {
  speed = std::fabs(speed);
  const double tips = speed * diameter / 2, turns = speed / kTurn;
  if (tips < 1) return 0;
  const double thrust = 0.1 * 1.225 * turns * turns * std::pow(diameter, 4);
  // A propeller of 10 inches that carries half a kilogramme is heard with about 72 dB at one metre.
  return 72 + 10 * std::log10(thrust / 5) + 25 * std::log10(tips / 85);
}

std::shared_ptr<const Recording> ReadWav(const std::string &file) {
  std::ifstream in(file, std::ios::binary);
  char riff[12];
  if (!in.read(riff, 12) || std::memcmp(riff, "RIFF", 4) || std::memcmp(riff + 8, "WAVE", 4)) throw std::runtime_error("sound: " + file + " is no WAV file");
  uint16_t format = 0, channels = 0, bits = 0;
  uint32_t rate = 0;
  auto out = std::make_shared<Recording>();
  char head[8];
  while (in.read(head, 8)) {
    uint32_t size;
    std::memcpy(&size, head + 4, 4);
    if (!std::memcmp(head, "fmt ", 4)) {
      std::vector<char> f(size);
      if (size < 16 || size > 1000 || !in.read(f.data(), size)) break;
      std::memcpy(&format, &f[0], 2), std::memcpy(&channels, &f[2], 2), std::memcpy(&rate, &f[4], 4), std::memcpy(&bits, &f[14], 2);
      if (format == 0xfffe && size >= 26) std::memcpy(&format, &f[24], 2);
    } else if (!std::memcmp(head, "data", 4)) {
      const size_t bytes = bits / 8;
      const bool known = (format == 1 && (bits == 8 || bits == 16 || bits == 24 || bits == 32)) || (format == 3 && bits == 32);
      if (!known || !channels || channels > 16 || rate < 1000) break;
      std::vector<char> data;
      // The size may be wrong when a program was stopped while it wrote.
      for (char block[65536]; data.size() < size && (in.read(block, static_cast<std::streamsize>(std::min<size_t>(sizeof block, size - data.size()))), in.gcount() > 0);) data.insert(data.end(), block, block + in.gcount());
      for (size_t i = 0; i + bytes * channels <= data.size(); i += bytes * channels) {
        double sum = 0;
        for (size_t c = 0; c < channels; ++c) {
          const char *p = &data[i + c * bytes];
          if (format == 3) {
            float v;
            std::memcpy(&v, p, 4), sum += v;
          } else if (bits == 8) sum += (static_cast<uint8_t>(*p) - 128) / 128.0;
          else {
            int32_t v = 0;
            std::memcpy(reinterpret_cast<char *>(&v) + 4 - bytes, p, bytes), sum += v / 2147483648.0;
          }
        }
        out->samples.push_back(static_cast<float>(sum / channels));
      }
      out->rate = rate;
      if (out->samples.empty()) break;
      return out;
    } else in.seekg(size + (size & 1), std::ios::cur);
  }
  throw std::runtime_error("sound: " + file + " is not a WAV file that robosim can read (PCM of 8 to 32 bits)");
}

Lightning LastLightning(double time, int before) {
  // At most one in each piece of 10 s, in two of three of them.
  Lightning out;
  for (auto piece = static_cast<int64_t>(std::floor(time / 10)); piece >= 0 && piece > time / 10 - 12; --piece) {
    const uint64_t h = Mixed(static_cast<uint64_t>(piece) * 2 + 77);
    const double at = 10 * (static_cast<double>(piece) + 0.9 * Share(h));
    if (at > time || Share(Mixed(h)) > 0.67 || before-- > 0) continue;
    const double way = kTurn * Share(Mixed(h + 1)), far = 400 + 5000 * std::pow(Share(Mixed(h + 2)), 1.5);
    return {true, time - at, {far * std::cos(way), far * std::sin(way), 800}, static_cast<uint32_t>(piece + 1)};
  }
  return out;
}

void SoundField::Run(const std::vector<SoundSource> &sources, size_t count, bool smooth) {
  const double seconds = static_cast<double>(count) / kSoundRate;
  for (auto &[key, v] : voices_) v.wanted = false;
  for (const SoundSource &s : sources) {
    auto [at, fresh] = voices_.try_emplace(s.key);
    Voice &v = at->second;
    v.wanted = true;
    if (fresh || v.now.kind != s.kind) {
      v = Voice{};
      v.now = v.before = s, v.random = Mixed(s.key) | 1, v.strikes = s.strikes;
      v.phase = kTurn * Share(Mixed(s.key + 1));  // propellers do not start together
      v.ring.assign(kRing, 0), v.side.assign(s.kind == SoundSource::kRotor ? kRing : 0, 0);
      if (!s.strikes) v.struck = 1e9;
      else v.struck = 0;
      continue;
    }
    v.before = v.now;
    const double share = smooth ? 1 - std::exp(-seconds / 0.04) : 1;
    const double speed = v.now.speed + (s.speed - v.now.speed) * share, load = v.now.load + (s.load - v.now.load) * std::min(share, seconds / 0.2 + 0.05);
    Point place;
    for (int k = 0; k < 3; ++k) {
      place[k] = v.now.at[k] + (s.at[k] - v.now.at[k]) * share;
      if (std::fabs(s.at[k] - v.now.at[k]) > 30) place[k] = s.at[k];  // it was put there
    }
    v.now = s, v.now.speed = speed, v.now.load = load, v.now.at = place;
  }
  for (auto it = voices_.begin(); it != voices_.end();) {
    Voice &v = it->second;
    v.on_before = v.on;
    v.on = v.wanted ? std::min(v.on + seconds / 0.02, 1.0) : std::max(v.on - seconds / 0.05, 0.0);
    if (!v.wanted) v.before = v.now;
    // It is still on its way when the thing is gone.
    if (!v.wanted && v.on <= 0 && (v.slow += seconds) > 3) it = voices_.erase(it);
    else {
      Make(v, count, seconds), ++it;
      const auto end = static_cast<double>(written_ + count);
      if (v.track.empty()) v.track.emplace_back(static_cast<double>(written_), v.before.at);
      v.track.emplace_back(end, v.now.at);
      while (v.track.size() > 2 && v.track[1].first < end - static_cast<double>(kRing)) v.track.pop_front();
    }
  }
  written_ += count;
}

double SoundField::DistanceThen(const Voice &v, const Point &ear, double now) {
  const auto to = [&](const Point &p) { return Length({ear[0] - p[0], ear[1] - p[1], ear[2] - p[2]}); };
  double distance = to(v.now.at);
  for (int i = 0; i < 6; ++i) {
    const double then = now - distance / kSpeed * kSoundRate;
    auto after = std::lower_bound(v.track.begin(), v.track.end(), then, [](const auto &a, double t) { return a.first < t; });
    double next;
    if (after == v.track.begin()) next = to(after->second);
    else if (after == v.track.end()) next = to(v.track.back().second);
    else {
      const auto &a = *std::prev(after), &b = *after;
      const double part = (then - a.first) / (b.first - a.first);
      next = to({a.second[0] + (b.second[0] - a.second[0]) * part, a.second[1] + (b.second[1] - a.second[1]) * part, a.second[2] + (b.second[2] - a.second[2]) * part});
    }
    if (std::fabs(next - distance) < 1e-5) return next;
    distance = next;
  }
  return distance;
}

void SoundField::Make(Voice &v, size_t count, double seconds) {
  const SoundSource &a = v.before, &b = v.now;
  auto &f = v.filter;
  const auto level = [&](const SoundSource &s) {
    switch (s.kind) {
      case SoundSource::kRotor: { const double l = RotorLevel(s.speed, s.size); return l > 0 ? Pascal(l + s.level) : 0; }
      case SoundSource::kEngine: return Pascal(68 + 10 * (Turns(s.speed) - 850) / 2450 + 8 * s.load + s.level);
      case SoundSource::kMotor: return s.speed > 0.02 ? Pascal(48 + 14 * std::log10(std::max(s.speed, 0.05)) + s.level) : 0;
      default: return Pascal(s.level > 0 ? s.level : 70);
    }
  };
  v.level_before = level(a), v.level = level(b);
  if (b.strikes != v.strikes) v.strikes = b.strikes, v.struck = 0, v.place = 0;
  const double kStep = 1 / kSoundRate;
  const bool silent = (v.level <= 0 && v.level_before <= 0) || (v.on <= 0 && v.on_before <= 0) || (b.kind == SoundSource::kThud && v.struck > 1.5) || (b.kind == SoundSource::kFile && !b.file);
  if (silent) {
    for (size_t i = 0; i < count; ++i) {
      v.ring[(written_ + i) % kRing] = 0;
      if (!v.side.empty()) v.side[(written_ + i) % kRing] = 0;
    }
    v.struck += seconds;
    return;
  }
  for (size_t i = 0; i < count; ++i) {
    const double t = (static_cast<double>(i) + 1) / static_cast<double>(count);
    const double speed = std::fabs(a.speed + (b.speed - a.speed) * t), loud = (v.level_before + (v.level - v.level_before) * t) * (v.on_before + (v.on - v.on_before) * t);
    double out = 0, side = 0;
    switch (b.kind) {
      case SoundSource::kRotor: {
        // The blades push the air again and again: a tone at each passing and its multiples, strongest beside the disc.
        v.phase += speed * kStep;
        if (v.phase > kTurn * 1000) v.phase -= kTurn * 1000;
        const double x = b.blades * v.phase, twice = 2 * std::cos(x);
        double s0 = 0, s1 = std::sin(x), size = 1, tones = 0;
        const int most = static_cast<int>(std::min(14.0, 9000 / std::max(b.blades * speed / kTurn, 1.0)));
        for (int k = 1; k <= most; ++k) {
          tones += size * s1;
          const double s2 = twice * s1 - s0;
          s0 = s1, s1 = s2, size *= k < 4 ? 0.66 : 0.8;
        }
        // No propeller is quite even: each turn is heard, too.
        tones += 0.22 * std::sin(v.phase) + 0.1 * std::sin(3 * v.phase + 1);
        // The air torn off the blades hisses, stronger when a blade comes by.
        const double tips = speed * b.size / 2, hiss = Band(Noise(v.random), std::clamp(28 * tips, 300.0, 6500.0), 0.9, f[0], f[1]) * (1 + 0.5 * std::sin(x));
        // The motor sings with its magnets.
        v.whine += 7 * speed * kStep;
        if (v.whine > kTurn * 1000) v.whine -= kTurn * 1000;
        const double sings = std::sin(v.whine) + 0.6 * std::sin(6 * v.whine);
        // The tones waver, since the air before a rotor is never still.
        f[2] += (Noise(v.random) * 14 - f[2]) * 0.0006;
        const double wavers = 1 + std::clamp(f[2], -0.6, 0.6);
        side = loud * (0.55 * wavers * tones + 0.5 * hiss + 0.05 * sings), out = loud * (0.18 * wavers * tones + 0.95 * hiss + 0.05 * sings);
        break;
      }
      case SoundSource::kEngine: {
        const double turns = Turns(speed), load = a.load + (b.load - a.load) * t;
        // The gears change within a moment, not at once.
        f[3] += (turns - f[3]) * (f[3] > 0 ? kStep / 0.12 : 1);
        v.phase += f[3] / 30 * kStep;  // four cylinders fire twice a turn
        const double part = v.phase - std::floor(v.phase);
        if (part < f[3] / 30 * kStep) f[4] = 1 + 0.25 * Noise(v.random);
        const double beat = f[4] * std::exp(-5 * part) * std::sin(kTurn * 1.5 * part + 0.3) + 0.3 * std::sin(M_PI * v.phase);
        const double rough = Noise(v.random) * std::exp(-7 * part) * (0.25 + 0.5 * load);
        // Tyres on the road, much louder when fast.
        const double road = speed > 0.3 ? Pascal(85 + 30 * std::log10(speed / 14)) : 0;
        const double tyres = Band(Noise(v.random), 850, 1.2, f[0], f[1]) * road * 2.6 * v.on;
        out = 1.6 * loud * Softly(beat + rough, 350 + 1500 * load + f[3] / 6, f[2]) + tyres;
        break;
      }
      case SoundSource::kMotor: {
        v.phase += kTurn * (90 + 420 * speed) * kStep * b.pitch;
        if (v.phase > kTurn * 1000) v.phase -= kTurn * 1000;
        out = 1.6 * loud * (0.5 * std::sin(v.phase) + 0.3 * std::sin(2 * v.phase + 0.4) + 0.2 * std::sin(5.02 * v.phase) + 0.9 * Band(Noise(v.random), 900, 1, f[0], f[1]));
        break;
      }
      case SoundSource::kFan:
        v.phase += kTurn * 145 * b.pitch * kStep;
        out = 2.4 * loud * (0.35 * std::sin(v.phase) + 0.15 * std::sin(2 * v.phase) + 1.3 * Softly(Band(Noise(v.random), 420, 1.3, f[0], f[1]), 1500, f[2]));
        break;
      case SoundSource::kHum:
        v.phase += kTurn * 100 * b.pitch * kStep;
        out = loud * (0.7 * std::sin(v.phase) + 0.35 * std::sin(2 * v.phase + 0.5) + 0.2 * std::sin(3 * v.phase) + 0.08 * std::sin(6 * v.phase));
        break;
      case SoundSource::kSiren:
        // Two tones, as in Europe: 440 and 585 Hz, each for 0.7 s.
        v.place += kStep;
        v.phase += kTurn * (std::fmod(v.place, 1.4) < 0.7 ? 440 : 585) * b.pitch * kStep;
        out = loud * std::tanh(2 * std::sin(v.phase) + 0.6 * std::sin(2 * v.phase)) * 0.9;
        break;
      case SoundSource::kBeep:
        // Of a truck that drives backwards.
        v.place += kStep;
        v.phase += kTurn * 1250 * b.pitch * kStep;
        out = loud * std::sin(v.phase) * std::clamp(std::min(std::fmod(v.place, 1.0), 0.5 - std::fmod(v.place, 1.0)) * 300, 0.0, 1.0);
        break;
      case SoundSource::kFile: {
        const auto &all = b.file->samples;
        v.place += b.pitch * b.file->rate * kStep;
        if (v.place >= static_cast<double>(all.size()) - 1) {
          if (!b.loop) { v.place = static_cast<double>(all.size()); break; }
          v.place = std::fmod(v.place, static_cast<double>(all.size()) - 1 > 0 ? static_cast<double>(all.size()) - 1 : 1);
        }
        const auto n = static_cast<size_t>(v.place);
        if (n + 1 < all.size()) out = loud * (all[n] + (all[n + 1] - all[n]) * (v.place - static_cast<double>(n)));
        break;
      }
      case SoundSource::kThud: {
        // Heavy things sound low.
        const double low = 420 * std::pow(std::max(b.size, 0.05), -0.3), s = v.struck + static_cast<double>(i) * kStep;
        out = loud * (std::exp(-22 * s) * std::sin(kTurn * low * s) + 0.6 * std::exp(-35 * s) * std::sin(kTurn * 2.3 * low * s) + 0.7 * std::exp(-90 * s) * Noise(v.random));
        break;
      }
    }
    v.ring[(written_ + i) % kRing] = static_cast<float>(out);
    if (!v.side.empty()) v.side[(written_ + i) % kRing] = static_cast<float>(side);
  }
  if (b.kind != SoundSource::kRotor && b.kind != SoundSource::kMotor && v.phase > 1e6 && b.kind != SoundSource::kEngine) v.phase = std::fmod(v.phase, kTurn);
  v.struck += seconds;
}

void SoundField::Hear(Ear &ear, const Weathering &weather, float *out, size_t count) {
  std::fill(out, out + count, 0.f);
  const uint64_t first = written_ - count;
  for (auto &[key, v] : voices_) {
    Point to{ear.at[0] - v.now.at[0], ear.at[1] - v.now.at[1], ear.at[2] - v.now.at[2]};
    const double straight = std::max(Length(to), 0.05), distance = std::max(DistanceThen(v, ear.at, static_cast<double>(written_)), 0.05);
    auto &way = ear.ways[key];
    const double from = way.distance < 0 || std::fabs(way.distance - distance) > 60 ? distance : way.distance;
    way.distance = distance;
    if (std::max(distance, from) / kSpeed * kSoundRate + static_cast<double>(count) + 4 > static_cast<double>(kRing)) continue;
    // Beside the disc of a rotor its tones are loud, below it the wash.
    const double along = std::fabs(to[0] * v.now.axis[0] + to[1] * v.now.axis[1] + to[2] * v.now.axis[2]) / straight;
    const auto beside = static_cast<float>(v.side.empty() ? 0 : 1 - along), above = static_cast<float>(v.side.empty() ? 1 : along);
    // Air takes the high tones.
    const auto keeps = static_cast<float>(1 - std::exp(-kTurn * 20000 / (1 + distance / 35) / kSoundRate));
    for (size_t i = 0; i < count; ++i) {
      const double d = from + (distance - from) * (static_cast<double>(i) + 1) / static_cast<double>(count);
      const double at = static_cast<double>(i) - d / kSpeed * kSoundRate;
      const double whole = std::floor(at);
      const auto part = static_cast<float>(at - whole);
      const uint64_t n = first + kRing * 4 + static_cast<uint64_t>(static_cast<int64_t>(whole));
      const size_t p = n % kRing, q = (n + 1) % kRing;
      float value = (v.ring[p] + (v.ring[q] - v.ring[p]) * part) * above;
      if (beside > 0) value += (v.side[p] + (v.side[q] - v.side[p]) * part) * beside;
      way.dull += (value - way.dull) * keeps;
      out[i] += way.dull / static_cast<float>(std::max(d, 0.25));
    }
  }
  if (ear.ways.size() > voices_.size() + 50)
    for (auto it = ear.ways.begin(); it != ear.ways.end();) it = voices_.count(it->first) ? std::next(it) : ear.ways.erase(it);

  if (!ear.random) ear.random = Mixed(ear.seed) | 1;
  auto &f = ear.filter;
  const double rain = ear.rain, wind = ear.wind;
  const double follow = 1 - std::exp(-static_cast<double>(count) / kSoundRate / 0.3);
  ear.rain += (weather.rain - ear.rain) * follow, ear.wind += (weather.wind - ear.wind) * follow;
  if (rain > 0.02 || ear.rain > 0.02) {
    // Many drops hiss, single ones patter.
    const double loud = Pascal(43 + 15 * std::log10(std::max(ear.rain, 0.1)));
    const double before = rain > 0.02 ? Pascal(43 + 15 * std::log10(std::max(rain, 0.1))) : 0;
    for (size_t i = 0; i < count; ++i) {
      const double l = before + (loud - before) * static_cast<double>(i) / static_cast<double>(count);
      double x = 0.9 * Band(Noise(ear.random), 5200, 1.4, f[0], f[1]);
      if (ear.drop_left <= 0) ear.drop_left = static_cast<int>(-std::log(std::max(0.5 + 0.5 * Noise(ear.random), 1e-6)) * kSoundRate / (6 + 4 * std::min(ear.rain, 60.0))), ear.drop = 1.5 + 2 * Noise(ear.random);
      --ear.drop_left, ear.drop *= 0.994;
      x += Band(ear.drop * Noise(ear.random), 2600, 0.6, f[2], f[3]);
      out[i] += static_cast<float>(l * x);
    }
  }
  if (wind > 0.8 || ear.wind > 0.8) {
    for (size_t i = 0; i < count; ++i) {
      const double w = wind + (ear.wind - wind) * static_cast<double>(i) / static_cast<double>(count);
      const double l = w > 0.8 ? Pascal(18 + 42 * std::log10(w)) : 0;
      // A deep rumble, and above it the leaves and edges it blows around.
      const double n = Noise(ear.random);
      const double rumble = Softly(Softly(n, 60 + 12 * w, f[4]), 60 + 12 * w, f[5]) * 9;
      out[i] += static_cast<float>(l * (rumble + 0.35 * Band(n, 350 + 22 * w, 0.9, f[6], f[7])));
    }
  }
  if (weather.storm)
    for (int k = 0; k < 3; ++k) {
      const Lightning l = LastLightning(weather.time, k);
      if (!l.any) break;
      const double far = Length({l.at[0] - ear.at[0], l.at[1] - ear.at[1], l.at[2] - ear.at[2]});
      const double since = l.age - far / kSpeed;  // at the end of this piece
      const double lasts = 3 + 5 * Share(Mixed(l.number));
      if (since < 0 || since > lasts + 1) continue;
      const double loud = Pascal(118 - 20 * std::log10(far / 300)), hertz = 60 + 250 / (1 + far / 1000);
      uint64_t random = Mixed(l.number * 7919 + static_cast<uint64_t>(weather.time * 100)) | 1;
      for (size_t i = 0; i < count; ++i) {
        const double s = since - static_cast<double>(count - i) / kSoundRate;
        double swell = 0;
        // The parts of a long flash lie at different distances.
        for (int p = 0; p < 5; ++p) {
          const double at = lasts * 0.7 * p / 5 * (0.6 + 0.8 * Share(Mixed(l.number * 31 + p)));
          if (s > at) swell += (0.4 + 0.6 * Share(Mixed(l.number * 17 + p))) * std::exp(-(s - at) * 1.6) * std::min((s - at) * 40, 1.0);
        }
        out[i] += static_cast<float>(loud * swell * 4 * Softly(Softly(Noise(random), hertz, f[8 + 2 * k]), hertz * 2, f[9 + 2 * k]));
      }
    }
}

}  // namespace robosim

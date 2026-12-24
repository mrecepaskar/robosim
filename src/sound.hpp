// What the world sounds like: every source makes its own sound from what it does (a propeller from its speed), and every
// ear hears it later, softer and duller by the distance. That a sound comes later is computed for each sample, so that
// what flies past changes its pitch, and several microphones can tell where a sound comes from. Pressures are in pascal.
#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace robosim {

using Point = std::array<double, 3>;
constexpr double kSoundRate = 48000;

/// A file of sound, one channel, -1 to 1.
struct Recording {
  std::vector<float> samples;
  double rate = 48000;
};
std::shared_ptr<const Recording> ReadWav(const std::string &file);  // throws

/// One thing that makes a sound, at one moment.
struct SoundSource {
  enum Kind { kRotor, kEngine, kMotor, kFan, kHum, kSiren, kBeep, kFile, kThud };
  uint64_t key = 0;       // the same as long as it is the same thing
  Kind kind = kRotor;
  Point at{};
  Point axis{0, 0, 1};    // of a rotor, unit vector
  double speed = 0;       // rotor: rad/s; engine and motor: m/s of the vehicle
  double load = 0;        // engine: 0 to 1
  double size = 0.25;     // rotor: diameter, m; thud: kg
  double blades = 2;
  double level = 0;       // dB at 1 m; rotors, engines and motors have their own by what they do, and this comes on top
  double pitch = 1;
  std::shared_ptr<const Recording> file;
  bool loop = true;
  uint32_t strikes = 0;   // thud and file that plays once: it starts again when this grows
  double strength = 0;    // thud: m/s
};
SoundSource::Kind SoundNamed(const std::string &name);  // throws
const char *NameOf(SoundSource::Kind kind);

/// dB at 1 m of a rotor: grows with its thrust and much with the speed of its tips.
double RotorLevel(double speed, double diameter);
/// The diameter that belongs to a motor constant (N per (rad/s)^2).
double RotorSize(double motor_constant);

struct Weathering {
  double rain = 0;     // mm/h at the ear
  double wind = 0;     // m/s that blow past it
  double time = 0;     // for thunder
  bool storm = false;
};

/// Lightning comes by chance, but always the same at the same time of a simulation.
struct Lightning {
  bool any = false;
  double age = 0;      // seconds
  Point at{};          // where it struck, from the origin of the world
  uint32_t number = 0;
};
Lightning LastLightning(double time, int before = 0);

struct Ear {
  Point at{};
  uint64_t seed = 1;
  // What follows belongs to SoundField.
  struct Way {
    double distance = -1;
    float dull = 0;
  };
  std::map<uint64_t, Way> ways;
  double rain = 0, wind = 0;
  std::array<double, 14> filter{};
  uint64_t random = 0;
  double drop = 0;
  int drop_left = 0;
};

/// Runs in the time of the simulation for microphones, and in that of the wall for people at the screen.
class SoundField {
 public:
  /// The next `count` samples of all sources. With `smooth` it follows sudden changes softly.
  void Run(const std::vector<SoundSource> &sources, size_t count, bool smooth);
  /// The same samples as they come to an ear.
  void Hear(Ear &ear, const Weathering &weather, float *pascal, size_t count);
  void Clear() { voices_.clear(); }

 private:
  struct Voice {
    SoundSource now, before;
    double on = 0, on_before = 0;  // comes and goes softly
    bool wanted = true;
    double phase = 0, whine = 0, place = 0, slow = 0;
    double level = 0, level_before = 0;  // Pa at 1 m
    std::array<double, 8> filter{};
    uint64_t random = 0;
    uint32_t strikes = 0;
    double struck = 1e9;         // seconds since then
    std::deque<std::pair<double, Point>> track;  // samples since the start, and where it was
    std::vector<float> ring, side;  // the sound along the axis of a rotor and beside it
  };
  /// Where it was when it made what the ear hears now.
  static double DistanceThen(const Voice &voice, const Point &ear, double now);
  static constexpr size_t kRing = 1 << 17;  // 2.7 s, 930 m
  void Make(Voice &voice, size_t count, double sound_time);
  std::map<uint64_t, Voice> voices_;
  uint64_t written_ = 0;
};

}  // namespace robosim

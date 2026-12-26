// What the glass and the sensor of a real camera do to a picture, beyond the bending of its lens (camera.hpp): dim
// corners, colour fringes, a soft image, rows read one after the other, noise, and faults: dirt, scratches, a crack, mist
// or ice on the glass, dead pixels. A host draws the rest: depth of field, exposure, the blur of motion, flares.
#pragma once

#include <array>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

namespace robosim {

struct Optics {
  // For the host.
  double f_number = 0;       // 0: a pinhole, all is sharp
  double focus = 0;          // metres; 0: far away
  double sensor = 6.17;      // width in mm
  double shutter = 0;        // seconds; 0: as usual
  double iso = 100;
  bool manual = false;       // the exposure follows shutter, iso and f_number instead of the scene
  double ev = 0;             // stops brighter
  double bloom = 1, flare = 0;  // times the usual
  // Done here.
  double vignetting = 0;     // 0 to 1: what the corners lose
  double aberration = 0;     // pixels between red and blue in the corners
  double blur = 0;           // sigma in pixels
  double rolling = 0;        // seconds from the first row to the last
  double dirt = 0, scratches = 0, crack = 0, mist = 0, ice = 0;  // 0 to 1
  double dead = 0;           // share of the pixels
  bool Changes() const;      // the picture, here

  /// Takes "f_number" and so on; false when there is no such setting. Throws when the value makes no sense.
  bool Set(const std::string &key, const std::string &text);
  std::string Tell() const;
};

/// How a camera turns, for its rows: radians a second about right, down and forwards.
using Turning = std::array<double, 3>;

class GlassAndSensor {
 public:
  explicit GlassAndSensor(uint32_t seed) : seed_(seed), random_(seed) {}
  void Set(const Optics &optics) { optics_ = optics, width_ = 0; }
  const Optics &Settings() const { return optics_; }
  /// fx, fy, cx, cy: of the pinhole behind the picture.
  void Work(std::vector<uint8_t> &rgb, uint32_t width, uint32_t height, const std::array<double, 4> &pinhole, const Turning &turning);

 private:
  void Prepare(uint32_t width, uint32_t height);
  void Roll(std::vector<uint8_t> &rgb, const std::array<double, 4> &pinhole, const Turning &turning) const;
  void Soften(std::vector<uint8_t> &rgb) const;
  void Fringe(std::vector<uint8_t> &rgb) const;
  void Soil(std::vector<uint8_t> &rgb) const;
  void Sense(std::vector<uint8_t> &rgb);
  void Freeze();                        // draws how ice will grow
  void Ice(std::vector<uint8_t> &rgb) const;

  Optics optics_;
  const uint32_t seed_;
  std::minstd_rand random_;
  uint32_t width_ = 0, height_ = 0;     // of what follows
  std::vector<float> clear_, shine_;    // per pixel: what gets through, and what comes from elsewhere instead
  std::vector<int16_t> shift_;          // a crack moves the picture beside it: x, y
  std::vector<uint32_t> dead_;          // pixels
  uint32_t ice_wide_ = 0, ice_high_ = 0;     // a coarser grid: ice lies before the glass, out of focus
  std::vector<float> ice_when_, ice_thick_;  // at which `ice` it reaches a place, and how much light it spreads there
  std::vector<float> ice_now_;               // the same as of now, 0 to 1
  std::vector<float> normal_;
};

}  // namespace robosim

// Water and ice on the glass before a camera.
//
// The camera looks far away, so the glass is out of focus: each pixel gathers its light through a disc of the glass as wide
// as the opening of the lens. Where water or ice lies, its tilted surface sends that light elsewhere. So a drop is no
// picture of a drop but a soft place, dark above and bright below, as the world stands on its head in it. Drops come as the
// rain and the motion of the camera bring them; the wind and gravity push them, and they run together, leave a trail and
// dry. In frost they freeze where they are, and the ice grows with each that follows, or with the droplets of a cloud.
#pragma once

#include <array>
#include <cstdint>
#include <random>
#include <vector>

namespace robosim {

// What meets the glass now.
struct Wetting {
  double hits = 0;                    // drops per square metre and second
  double slope = 2.5;                 // of their sizes: exp(-slope * mm)
  std::array<double, 2> down{0, 1};   // where a drop runs in the picture (right, down), up to length 1
  std::array<double, 3> air{};        // m/s, how the air passes the camera: to the right, down and forwards
  double cloud = 0;                   // grams of droplets in a cubic metre of a cloud
  double cold = 0;                    // degrees that the air is below freezing; less than 0: warmer
};

class LensDrops {
 public:
  // The glass is so wide that the picture covers `glass_mm` of it.
  LensDrops(double glass_mm, uint32_t seed);
  // Half the width of the picture as a tangent, and the opening of the lens.
  void Look(double tangent, double pupil_mm);
  // Ice that a user asks for, 0 to 1: as if frozen rain had left up to a millimetre of it. The same each time.
  void Cover(double ice);
  // Call for each picture before Paint. When the time goes back the glass is dry again.
  void Step(int64_t time, const Wetting &wetting);
  void Paint(uint8_t *rgb, uint32_t width, uint32_t height);
  size_t Count() const { return drops_.size(); }  // liquid ones, and those that are still freezing
  double Ice() const;                             // mm that have grown, in the middle of the picture

 private:
  struct Drop {
    double x, y;     // mm from the middle, right and down
    double a, h;     // mm, half as wide as it is, and its height
    double ice;      // the frozen part, 0 to 1
    double age;      // seconds
    double run;      // mm since it left something behind
    float turn[2];   // its shape
  };
  struct Layer {     // ice
    std::vector<float> high, milk;  // mm; and how much light it scatters, as an optical depth
    bool any = false;
  };
  double Random() { return std::uniform_real_distribution<double>(0, 1)(random_); }
  void Move(double passed, const Wetting &wetting);
  void Rain(double passed, const Wetting &wetting);
  void Add(Drop drop);
  bool Join(size_t which);
  void Freeze(Layer &to, const Drop &drop, double milk);
  template <typename Work> void Each(const Drop &drop, const Work &work) const;
  std::array<double, 2> Wind(double x, double y, const std::array<double, 3> &air) const;

  double glass_, tangent_ = 0.5, pupil_ = 1.5;
  std::mt19937 random_;
  int64_t last_ = -1;
  std::vector<Drop> drops_;
  // A grid over the glass and a rim around it.
  static constexpr int kWide = 560, kHigh = 560;
  double cell_;                      // mm
  Layer grown_, asked_;
  double cover_ = 0;
  int covered_ = 0;                  // drops of asked_ so far
  std::mt19937 cover_random_;
  const uint32_t seed_;
};

// The drops that `rain` (mm an hour) brings to a square metre, when its normal points along `way` and it
// moves with `speed` through the air (both in the world frame).
void RainHits(double rain, const std::array<double, 3> &way, const std::array<double, 3> &speed, Wetting &out);

}  // namespace robosim

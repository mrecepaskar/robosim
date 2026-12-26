// Rain drops on the glass before a camera.
//
// Each lies out of focus, so it is soft, and works as a tiny lens itself: in it the whole scene
// stands on its head. Drops come as the rain and the motion of the camera bring them, run down
// when they are heavy, and dry. In frost they turn to ice: white, and there to stay until it thaws. The smaller the glass, the more a drop hides, and the softer it is.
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
  std::array<double, 2> down{0, 1};  // where a drop runs in the picture (right, down), up to length 1
  double cold = 0;                    // degrees that the air is below freezing; less than 0: warmer
};

class LensDrops {
 public:
  LensDrops(double glass_mm, uint32_t seed) : glass_(glass_mm), random_(seed) {}
  // Call for each picture before Paint. When the time goes back the glass is dry again.
  void Step(int64_t time, const Wetting &wetting);
  void Paint(uint8_t *rgb, uint32_t width, uint32_t height);
  size_t Count() const { return drops_.size(); }

 private:
  struct Drop {
    double x, y;     // in half pictures wide from the middle
    double radius;   // the same
    double speed;    // per second, down
    double end;      // seconds
    double turn[2];  // its shape
    double ice;      // the frozen part, 0 to 1
  };
  double Random() { return std::uniform_real_distribution<double>(0, 1)(random_); }
  double glass_;
  std::mt19937 random_;
  int64_t last_ = -1;
  std::vector<Drop> drops_;
  std::vector<float> small_;  // the picture, blurred
};

// The drops that `rain` (mm an hour) brings to a square metre, when its normal points along `way` and it
// moves with `speed` through the air (both in the world frame).
void RainHits(double rain, const std::array<double, 3> &way, const std::array<double, 3> &speed, Wetting &out);

}  // namespace robosim

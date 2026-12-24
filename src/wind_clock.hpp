// The wind of a world over time: what the user has set, recordings, gusts. The field itself is in wind.hpp.
#pragma once

#include <deque>
#include <random>
#include <string>
#include <vector>

#include "robosim/core.h"
#include "wind.hpp"

namespace robosim {

// Measured wind: a table with a line for each time. It starts again at its end.
struct WindRecord {
  struct Point {
    double time;
    gz::math::Vector3d wind;  // m/s, x east, y north, z up
  };
  std::vector<Point> points;
  double length = 0, every = 0, mean_speed = 0;
  bool own_direction = false;
  gz::math::Vector3d At(double time) const;
  // Throws std::runtime_error with the line that is wrong. `direction`: where it blows from when the file does not say.
  static WindRecord Read(const std::string &path, double direction);
};

// The file for a name as the user gives it: a path, or one of the recordings in ~/robosim/wind or the package.
std::string FindWindRecord(const std::string &name, const std::string &world_folder);

// Where a wind goes that blows from `degrees`, as a compass has them: 0 north, 90 east. x is east, y north.
gz::math::Vector3d WindFrom(double degrees, double speed);

class WindClock {
 public:
  static rs_wind Calm();
  static void Check(const rs_wind &wind);  // throws when a value is not valid
  // Throws when the recording cannot be read, and leaves everything as it was.
  void Set(const rs_wind &wind, const std::string &world_folder);
  const rs_wind &Settings() const { return settings_; }
  void Gust(double speed, double duration);
  void Restart();
  const WindNow &Step(double time, double passed);
  const WindNow &Now() const { return now_; }
  gz::math::Vector3d At(const gz::math::Vector3d &place) { return field_.At(now_, place); }
  // Speed and direction for a curve: the whole recording, or else the last minute at the reference height.
  void Graph(size_t points, float *speed, float *direction, double *span, double *at) const;

 private:
  double Blow(double time);
  rs_wind settings_ = Calm();
  WindRecord record_;
  WindNow now_;
  WindField field_;
  double time_ = 0, mean_speed_ = 0;
  struct One {
    double from, duration, speed;
  };
  std::vector<One> gusts_;
  double next_gust_ = 0;
  std::mt19937 random_{1};
  std::deque<std::array<float, 3>> past_;  // time, speed, direction
};

}  // namespace robosim

// Batteries of models: lithium cells that sag under load and in the cold, feed the motors, and run empty.
//
//   <model> <robosim:battery name="main" cells="4" capacity="5" charge="1"/> </model>
//
// Published like Gazebo's battery on /model/MODEL/battery/NAME/state.
#pragma once

#include <memory>
#include <string>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>

namespace robosim {

/// One lithium polymer pack, and what it does when a power is taken from it. No knowledge of Gazebo.
class Pack {
 public:
  double cells = 4, capacity = 5;     // in series, Ah
  double charge = 1;                  // 0 to 1
  double resistance = 0;              // mOhm for each cell at 25 C when new; 0: 15 / capacity
  double kelvin = 298.15;             // of the cells
  double voltage = 16.8, current = 0; // at the plug
  /// Takes `watts` for so many seconds out of it; the air around it is so warm.
  void Take(double watts, double seconds, double around);
  /// Of one cell that rests.
  static double Rest(double charge);
  double Ohms() const;                // of the pack now
  bool Empty() const { return empty_; }

 private:
  double sag_ = 0;                    // V that come slowly and go slowly
  double low_ = 0;                    // s for which the voltage has been too low
  bool empty_ = false;
};

class Batteries {
 public:
  Batteries();
  ~Batteries();
  void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm);
  /// "model=x500_0 charge=0.3"; gives a model a battery when it has none. Without a model it lists all.
  std::string Tell(const std::string &words);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace robosim

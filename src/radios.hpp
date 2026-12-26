// Radio modules of models and of places on the ground: who hears whom, through which walls, with which delay; docs/radio.md.
//
//   <model> <robosim:radio name="datalink" profile="esp32c5_6m" at="0,0,0.1"/> </model>
//   <world> <robosim:radio name="ground" place="0,0,2" profile="esp32c5_6m"/> <robosim:radio_air walls="yes"/> <robosim:jammer name="j" at="50,0,2" power="30"/>
//
// Programs talk through topics (gz.msgs.Dataframe) or through UDP ports, such as MAVLink between PX4 and a ground station.
#pragma once

#include <functional>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>

namespace robosim {

class Radios {
 public:
  struct Hit {
    double range = 0;    // infinity: nothing
    bool earth = false;  // the ground, which lets nothing through
  };
  /// The first surface on that way from `near` on that does not belong to one of these models. `leaves`: those count as well.
  using Look = std::function<Hit(const double from[3], const double way[3], double near, double far, bool leaves, const std::set<gz::sim::Entity> &without)>;
  explicit Radios(Look look);
  ~Radios();
  void ReadScene(const gz::sim::EntityComponentManager &ecm);
  void PostUpdate(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm);
  /// "radio=x500_0/radio power=10", "model=x500_0 profile=sik_433", "from=a to=b", "links", "air exponent=2.2", "jammer=j at=0,0,2"; docs/radio.md.
  std::string Tell(const std::string &words);
  /// What belongs to the world and changed since the last call: radios without a model, the air, the jammers.
  bool Changed(std::vector<std::string> &radios, std::vector<std::string> &air, std::vector<std::string> &jammers);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

/// Decibels that an edge takes which stands `height` metres into the straight way (below 0: under it); ITU-R P.526.
double KnifeEdge(double height, double before, double after, double wavelength);

}  // namespace robosim

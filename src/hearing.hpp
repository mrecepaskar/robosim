// What makes sounds in a world, and who hears them: microphones of models, in the time of the simulation, and a person at the screen.
//
//   propellers        by the speed of every MulticopterMotorModel
//   vehicles          with a drive: a combustion engine from 400 kg on, else electric motors
//   crashes           when a model stops or starts at once
//   anything else     <robosim:sound kind="siren" level="100"/> or file="horn.wav" in a <model> or <link>, or SDF's <audio_source>,
//                     or in the world, by the name of a model: <robosim:sound model="truck" kind="beep"/>
//   weather           rain, wind and thunder
#pragma once

#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>

#include "robosim/core.h"
#include "sound.hpp"
#include "video.hpp"

namespace robosim {

class Hearing {
 public:
  /// The weather at a place for an ear that moves so fast.
  using Outside = std::function<Weathering(const Point &at, const Point &velocity)>;
  explicit Hearing(Outside outside);
  ~Hearing();
  void ReadScene(const gz::sim::EntityComponentManager &ecm);
  /// After every step.
  void Update(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm);
  /// The next `frames` pairs of samples for the left and the right ear of a person, 48000 a second, -1 to 1.
  void Listen(const rs_pose &head, float *stereo, size_t frames);
  /// "volume=0.5", "model=truck kind=beep level=90", "record=FILE.wav microphone=robot/ear", "stop=FILE.wav"; docs/sound.md.
  std::string Tell(const std::string &words);
  /// For the sound of a film: the microphone of this name, or without a name an ear at this entity. Throws when there is none.
  SoundLine Line(const std::string &microphone, uint64_t place);
  /// Settings of the world that changed since the last call, to be written into its file: one list of words for each sound.
  bool Changed(std::vector<std::string> &sounds);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace robosim

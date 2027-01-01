// Gives back the memory of what sdformat keeps beside the parts of a model and nobody reads again.
//
// Every element of a loaded file has its own copy of the whole description of what may stand in it: about 400 KB for a visual,
// however small. A village of 200 houses came to 2 GB. What the file says stays, so that models can still be written back.
#pragma once

#include <malloc.h>

#include <set>
#include <string>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Model.hh>
#include <sdf/Element.hh>
#include <sdf/Model.hh>

namespace robosim {

/// The large parts, which nobody adds to a model that has been read. Who saves a world does add others, such as an inertia or a place.
inline void Shorten(const sdf::ElementPtr &what) {
  static const std::set<std::string> large{"visual", "collision", "sensor", "particle_emitter", "projector", "geometry", "material", "surface"};
  for (size_t i = 0; i < what->GetElementDescriptionCount(); ++i) {
    const auto below = what->GetElementDescription(static_cast<unsigned>(i));
    large.count(below->GetName()) ? below->Reset() : Shorten(below);
  }
}

/// Plugins and sensors keep theirs: those who read them may ask for a default.
inline void Lighten(const sdf::ElementPtr &e) {
  if (e->GetName() == "plugin" || e->GetName() == "sensor") return;
  Shorten(e);
  for (auto child = e->GetFirstElement(); child; child = child->GetNextElement()) Lighten(child);
}

class LeanSdf : public gz::sim::System, public gz::sim::ISystemReset, public gz::sim::ISystemPostUpdate {
 public:
  // Without this gz-sim drops the system when the world is reset.
  void Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &) override {}

  // After the physics, which still asks the new collisions for defaults.
  void PostUpdate(const gz::sim::UpdateInfo &, const gz::sim::EntityComponentManager &ecm) override {
    size_t models = 0;
    ecm.EachNew<gz::sim::components::ModelSdf>([&](const gz::sim::Entity &, const gz::sim::components::ModelSdf *model) {
      if (const auto e = model->Data().Element()) Lighten(e), ++models;
      return true;
    });
    if (models > 20) malloc_trim(0);
  }
};

}  // namespace robosim

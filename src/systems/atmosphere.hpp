// What the barometer, the air speed sensor and the receiver for satellites share. They take the place of Gazebo's own systems
// (same library and class names), which take the ground of the world for the level of the sea and know no errors.
#pragma once

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <unordered_map>

#include <gz/msgs/Utility.hh>
#include <gz/sensors/Noise.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Sensor.hh>
#include <gz/sim/components/SphericalCoordinates.hh>
#include <gz/sim/components/Wind.hh>
#include <gz/transport/Node.hh>
#include <gz/transport/TopicUtils.hh>
#include <sdf/Sensor.hh>

#include "../air.hpp"
#include "../errors.hpp"
#include "../messages.hpp"

namespace robosim {

namespace sim = gz::sim;

/// Height of the origin of the world above the sea.
inline double Elevation(const sim::EntityComponentManager &ecm) {
  const auto where = ecm.Component<sim::components::SphericalCoordinates>(sim::worldEntity(ecm));
  return where ? where->Data().ElevationReference() : 0;
}

/// Finds the sensors with one component and calls Measure for each when it is due.
template <typename Component, typename Message>
class AirSensors : public sim::System, public sim::ISystemPreUpdate, public sim::ISystemPostUpdate {
 public:
  void PreUpdate(const sim::UpdateInfo &, sim::EntityComponentManager &ecm) override {
    const auto add = [&](const sim::Entity &entity, const Component *component) {
      if (sensors_.count(entity)) return true;
      One &one = sensors_[entity];
      one.sensor = component->Data();
      const std::string scoped = sim::scopedName(entity, ecm, "/");
      std::string topic = one.sensor.Topic().empty() ? scoped + suffix_ : one.sensor.Topic();
      topic = gz::transport::TopicUtils::AsValidTopic(topic);
      if (topic.empty()) {
        gzerr << "Not a valid sensor topic: " << one.sensor.Topic() << "\n";
        return true;
      }
      if (topic[0] != '/') topic = '/' + topic;
      one.publisher = one.node.template Advertise<Message>(topic);
      one.frame = SensorFrame(one.sensor, sim::scopedName(entity, ecm, "::", false));
      one.link = sim::Link(ecm.ParentEntity(entity));
      one.link.EnableVelocityChecks(ecm, true);
      ecm.SetComponentData<sim::components::SensorTopic>(entity, topic);
      return true;
    };
    // Not EachNew: a model that a program or the window adds comes later in the step than this, and is no longer new in the next one.
    // Nor are the sensors after a reset, which makes this system anew.
    ecm.Each<Component>(add);
  }

  void PostUpdate(const sim::UpdateInfo &info, const sim::EntityComponentManager &ecm) override {
    ecm.EachRemoved<Component>([&](const sim::Entity &entity, const Component *) { return sensors_.erase(entity), true; });
    if (info.paused) return;
    for (auto &[entity, one] : sensors_) {
      const double rate = one.sensor.UpdateRate(), now = std::chrono::duration<double>(info.simTime).count();
      if (rate > 0 && one.last >= 0 && now >= one.last && std::floor(now * rate + 1e-6) <= std::floor(one.last * rate + 1e-6)) continue;
      const double passed = one.last < 0 || now < one.last ? 0 : now - one.last;
      one.last = now;
      if (!one.publisher.HasConnections()) continue;
      const SensorErrors &errors = ErrorsOf(ecm, entity);
      if (errors.Of("dead") > 0 || !Speaks(ecm, entity)) continue;
      if (errors.Of("stuck") > 0 && said_.count(entity)) {
        Message again = said_[entity];
        *again.mutable_header()->mutable_stamp() = gz::msgs::Convert(info.simTime);
        one.publisher.Publish(again);
        continue;
      }
      Message message;
      *message.mutable_header()->mutable_stamp() = gz::msgs::Convert(info.simTime);
      SetField(message.mutable_header(), "frame_id", one.frame);
      Measure(ecm, entity, one, passed, message);
      one.publisher.Publish(message);
      if (errors.Any()) said_[entity] = message;
      else if (!said_.empty()) said_.erase(entity);
    }
  }

 protected:
  struct One {
    sdf::Sensor sensor;
    sim::Link link;
    std::string frame;
    gz::transport::Node node;  // one each: a node cannot advertise the same topic twice
    gz::transport::Node::Publisher publisher;
    gz::sensors::NoisePtr noise;
    double last = -1;
    double Noisy(const sdf::Noise &model, double value, double passed) {
      if (model.Type() == sdf::NoiseType::NONE) return value;
      if (!noise) noise = gz::sensors::NoiseFactory::NewNoiseModel(model);
      return noise->Apply(value, passed);
    }
  };
  explicit AirSensors(const char *suffix) : suffix_(suffix) {}
  virtual bool Speaks(const sim::EntityComponentManager &, sim::Entity) { return true; }
  virtual void Measure(const sim::EntityComponentManager &ecm, sim::Entity entity, One &one, double passed, Message &out) = 0;

 private:
  std::string suffix_;
  std::unordered_map<sim::Entity, One> sensors_;
  std::unordered_map<sim::Entity, Message> said_;  // the last word of those with errors
};

}  // namespace robosim

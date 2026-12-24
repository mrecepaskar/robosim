// The receiver for satellites. Without <robosim:errors> it knows its place exactly, but for the <noise> of the sensor, as in Gazebo.
#include <deque>
#include <random>

#include <gz/msgs/navsat.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/components/NavSat.hh>
#include <sdf/NavSat.hh>

#include "../errors.hpp"
#include "atmosphere.hpp"

namespace gz::sim::systems {

class NavSat : public robosim::AirSensors<components::NavSat, msgs::NavSat> {
 public:
  NavSat() : AirSensors("/navsat") {}

 private:
  struct State {
    std::mt19937_64 random{1};
    robosim::Wander slow[3], fast[3], speed[3], echo[3];
    sensors::NoisePtr noise[4];
    std::deque<std::pair<double, msgs::NavSat>> later;
    bool silent = false;
  };
  std::unordered_map<Entity, State> states_;

  bool Speaks(const EntityComponentManager &ecm, Entity entity) override {
    const auto &errors = robosim::ErrorsOf(ecm, entity);
    if (errors.Of("satellites") > 0)
      if (const auto *sky = ecm.Component<robosim::ReceptionComponent>(entity); sky && sky->Data().satellites < 4) return false;
    return true;
  }

  void Measure(const EntityComponentManager &ecm, Entity entity, One &one, double passed, msgs::NavSat &out) override {
    const auto place = worldPose(entity, ecm);
    const auto link = worldPose(one.link.Entity(), ecm);
    const auto world = worldEntity(ecm);
    const auto *earth = ecm.Component<components::SphericalCoordinates>(world);
    if (!earth) return;
    math::Vector3d velocity = one.link.WorldLinearVelocity(ecm, link.Rot().RotateVectorReverse(place.Pos() - link.Pos())).value_or(math::Vector3d::Zero);
    auto [state, fresh] = states_.try_emplace(entity);
    State &s = state->second;
    if (fresh) s.random.seed(entity * 7919);
    const auto &errors = robosim::ErrorsOf(ecm, entity);
    math::Vector3d off;  // east, north, up
    const double accuracy = errors.Of("accuracy");
    if (errors.Any()) {
      robosim::Reception sky;
      if (const auto *c = ecm.Component<robosim::ReceptionComponent>(entity); c && errors.Of("satellites") > 0) {
        sky = c->Data();
        robosim::SetField(out.mutable_header(), "satellites", std::to_string(sky.satellites));
        robosim::SetField(out.mutable_header(), "hidden", std::to_string(sky.hidden));
        robosim::SetField(out.mutable_header(), "hdop", std::to_string(sky.hdop));
        robosim::SetField(out.mutable_header(), "vdop", std::to_string(sky.vdop));
      }
      // The air and the orbits bend the place slowly, noise and echoes from walls quickly.
      for (int k = 0; k < 3; ++k) {
        const double one_sigma = accuracy / std::sqrt(2.0) * (k == 2 ? 1.6 * sky.vdop / 1.6 * std::sqrt(2.0) : sky.hdop);
        off[k] = s.slow[k].Step(passed, 0.9 * one_sigma, 400, s.random) + s.fast[k].Step(passed, 0.44 * one_sigma, 5, s.random) + s.echo[k].Step(passed, sky.echoes * (k == 2 ? 1.5 : 0.7), 12, s.random);
        velocity[k] += s.speed[k].Step(passed, 0.04 * accuracy * (k == 2 ? sky.vdop : sky.hdop) + 0.03 * sky.echoes, 0.5, s.random);
      }
      off += errors.Way("spoof", entity);
    }
    const auto &coordinates = earth->Data();
    // The place in the world's own axes, which may be turned against north.
    const double turn = coordinates.HeadingOffset().Radian(), c = std::cos(turn), n = std::sin(turn);
    const math::Vector3d moved = place.Pos() + math::Vector3d(c * off.X() + n * off.Y(), -n * off.X() + c * off.Y(), off.Z());
    // SphericalFromLocalPosition() mixes up the signs, for the sake of old worlds.
    const auto on_earth = coordinates.PositionTransform(moved, math::SphericalCoordinates::LOCAL2, math::SphericalCoordinates::SPHERICAL);
    double latitude = on_earth.X() * 180 / M_PI, longitude = on_earth.Y() * 180 / M_PI, altitude = on_earth.Z();
    if (const auto *settings = one.sensor.NavSatSensor()) {
      const auto noisy = [&](int which, const sdf::Noise &model, double &value) {
        if (model.Type() == sdf::NoiseType::NONE) return;
        if (!s.noise[which]) s.noise[which] = sensors::NoiseFactory::NewNoiseModel(model);
        value = s.noise[which]->Apply(value, passed);
      };
      noisy(0, settings->HorizontalPositionNoise(), latitude), noisy(0, settings->HorizontalPositionNoise(), longitude);
      noisy(1, settings->VerticalPositionNoise(), altitude);
      noisy(2, settings->HorizontalVelocityNoise(), velocity.X()), noisy(2, settings->HorizontalVelocityNoise(), velocity.Y());
      noisy(3, settings->VerticalVelocityNoise(), velocity.Z());
    }
    out.set_frame_id(one.frame);
    out.set_latitude_deg(latitude), out.set_longitude_deg(longitude), out.set_altitude(altitude);
    out.set_velocity_east(velocity.X()), out.set_velocity_north(velocity.Y()), out.set_velocity_up(velocity.Z());
    if (const double delay = errors.Of("delay"); delay > 0) {
      // What it says now was true a moment ago; the stamp tells when it comes.
      const double now = out.header().stamp().sec() + out.header().stamp().nsec() * 1e-9;
      if (!s.later.empty() && s.later.back().first > now) s.later.clear();
      s.later.emplace_back(now, out);
      while (s.later.size() > 1 && s.later[1].first <= now - delay + 1e-6) s.later.pop_front();
      const auto header = out.header();
      out = s.later.front().second;
      *out.mutable_header() = header;
    }
  }
};

}  // namespace gz::sim::systems

GZ_ADD_PLUGIN(gz::sim::systems::NavSat, gz::sim::System, gz::sim::ISystemPreUpdate, gz::sim::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(gz::sim::systems::NavSat, "gz::sim::systems::NavSat")

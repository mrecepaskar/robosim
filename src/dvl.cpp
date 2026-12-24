// The Doppler velocity log of boats and submarines (type "custom", gz:type "dvl"): a few beams of sound
// that measure how far the bottom is and how fast it goes by. Speaks like Gazebo's, which draws a depth
// picture for it; here rays do. It follows the bottom only: tracking the water itself finds no lock.
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

#include <gz/math/Matrix3.hh>
#include <gz/math/Pose3.hh>
#include <gz/msgs/dvl_velocity_tracking.pb.h>
#include <gz/transport/Node.hh>
#include <gz/transport/TopicUtils.hh>

#include "messages.hpp"
#include "ray_sensors.hpp"

namespace robosim {
namespace {

using gz::math::Matrix3d;
using gz::math::Quaterniond;
using gz::math::Vector3d;

struct Dvl : RaySensor {
  struct Beam {
    int id;
    Vector3d axis;               // in the sensor's frame
    std::vector<Vector3d> rays;  // over its cone
  };
  std::vector<Beam> beams;
  double range_min = 0.1, range_max = 100, stddev = 0;
  bool follows = false;
  Quaterniond to_reference = Quaterniond::Identity;
  gz::msgs::DVLVelocityTracking::DVLType type = gz::msgs::DVLVelocityTracking::DVL_TYPE_UNSPECIFIED;
  uint64_t count = 0;
  std::mt19937 random{std::random_device{}()};
  gz::transport::Node node;
  mutable gz::transport::Node::Publisher publisher;

  explicit Dvl(const RaySensorSpec &spec) : RaySensor(spec) {
    const auto sensor = spec.sensor.Element();
    if (!sensor->HasElement("gz:dvl")) throw std::runtime_error("a DVL needs the element gz:dvl");
    const auto e = sensor->GetElement("gz:dvl");
    range_min = e->Get<double>("minimum_range", range_min).first;
    range_max = e->Get<double>("maximum_range", range_max).first;
    to_reference = e->Get<gz::math::Pose3d>("reference_frame", gz::math::Pose3d::Zero).first.Rot().Inverse();
    const auto kind = e->Get<std::string>("type", "").first;
    if (kind == "piston") type = gz::msgs::DVLVelocityTracking::DVL_TYPE_PISTON;
    if (kind == "phased_array") type = gz::msgs::DVLVelocityTracking::DVL_TYPE_PHASED_ARRAY;
    if (e->HasElement("tracking") && e->GetElement("tracking")->HasElement("bottom_mode")) {
      const auto bottom = e->GetElement("tracking")->GetElement("bottom_mode");
      follows = bottom->Get<std::string>("when", "always").first != "never";
      if (bottom->HasElement("noise")) stddev = bottom->GetElement("noise")->Get<double>("stddev", 0).first;
    }
    if (e->HasElement("arrangement")) {
      const auto all = e->GetElement("arrangement");
      const double unit = all->HasAttribute("degrees") && all->Get<bool>("degrees") ? M_PI / 180 : 1;
      int id = -1;
      for (auto b = all->FindElement("beam"); b; b = b->GetNextElement("beam")) {
        id = b->HasAttribute("id") ? b->Get<int>("id") : id + 1;
        const double open = unit * b->Get<double>("aperture", M_PI / 2 / unit).first;
        const double turn = unit * b->Get<double>("rotation", 0).first, tilt = unit * b->Get<double>("tilt", 0).first;
        const auto along = [&](double off, double around) {
          const Vector3d down(std::sin(off) * std::cos(around), std::sin(off) * std::sin(around), -std::cos(off));
          const Vector3d t(down.X() * std::cos(tilt) + down.Z() * std::sin(tilt), down.Y(), down.Z() * std::cos(tilt) - down.X() * std::sin(tilt));
          return Vector3d(t.X() * std::cos(turn) + t.Y() * std::sin(turn), t.Y() * std::cos(turn) - t.X() * std::sin(turn), t.Z());
        };
        Beam beam{id, along(0, 0), {along(0, 0)}};
        for (const double off : {open / 4, open / 2})
          for (int k = 0; k < 16; ++k) beam.rays.push_back(along(off, k * M_PI / 8));
        beams.push_back(std::move(beam));
      }
    }
    if (beams.size() < 3) throw std::runtime_error("a DVL needs three beams or more");
    std::string topic = gz::transport::TopicUtils::AsValidTopic(spec.sensor.Topic().empty() ? spec.scope + "/dvl/velocity" : spec.sensor.Topic());
    if (topic.empty()) throw std::runtime_error("not a valid sensor topic: " + spec.sensor.Topic());
    if (topic[0] != '/') topic = '/' + topic;
    publisher = node.Advertise<gz::msgs::DVLVelocityTracking>(topic);
  }

  bool Wanted() const override { return publisher.HasConnections(); }
  bool NeedsMotion() const override { return true; }

  static void Fill(gz::msgs::DVLKinematicEstimate *to, const Vector3d &mean, const Matrix3d &covariance) {
    to->set_reference(gz::msgs::DVLKinematicEstimate::DVL_REFERENCE_SHIP);
    to->mutable_mean()->set_x(mean.X()), to->mutable_mean()->set_y(mean.Y()), to->mutable_mean()->set_z(mean.Z());
    for (int i = 0; i < 9; ++i) to->add_covariance(covariance(i / 3, i % 3));
  }

  void Scan(const RayView &view, const rs_pose &pose) override {
    const Quaterniond at(pose.q[0], pose.q[1], pose.q[2], pose.q[3]);
    gz::msgs::DVLVelocityTracking m;
    SetTime(m.mutable_header(), view.time);
    SetField(m.mutable_header(), "frame_id", frame);
    SetField(m.mutable_header(), "seq", std::to_string(count++));
    m.set_type(type);
    const auto motion = view.motions.find(id);
    const Vector3d speed = motion == view.motions.end() ? Vector3d::Zero : at.RotateVectorReverse({motion->second[0], motion->second[1], motion->second[2]});
    std::normal_distribution<double> noise(0, 1);
    double nearest = std::numeric_limits<double>::infinity();
    int locked = 0;
    Matrix3d normal = Matrix3d::Zero;
    Vector3d sum;
    for (const Beam &beam : beams) {
      auto *out = m.add_beams();
      out->set_id(beam.id);
      double range = std::numeric_limits<double>::infinity();
      if (follows)
        for (const Vector3d &ray : beam.rays) {
          const Vector3d d = at.RotateVector(ray);
          range = std::min(range, view.scene.Cast({pose.p[0], pose.p[1], pose.p[2]}, {d.X(), d.Y(), d.Z()}, range_min, range_max));
        }
      if (!std::isfinite(range)) continue;
      const Vector3d axis = to_reference.RotateVector(beam.axis);
      const Matrix3d outer(axis.X() * axis.X(), axis.X() * axis.Y(), axis.X() * axis.Z(), axis.Y() * axis.X(), axis.Y() * axis.Y(), axis.Y() * axis.Z(),
                           axis.Z() * axis.X(), axis.Z() * axis.Y(), axis.Z() * axis.Z());
      const double along = speed.Dot(beam.axis) + (stddev > 0 ? stddev * noise(random) : 0);
      Fill(out->mutable_velocity(), axis * along, outer * (stddev * stddev));
      out->mutable_range()->set_mean(range);
      out->set_locked(true);
      nearest = std::min(nearest, range);
      normal = normal + outer;
      sum += axis * along;
      ++locked;
    }
    // Three beams that do not lie in one plane give the whole velocity, more give it better.
    if (locked >= 3 && std::fabs(normal.Determinant()) > 1e-9) {
      const Matrix3d inverse = normal.Inverse();
      m.mutable_target()->set_type(gz::msgs::DVLTrackingTarget::DVL_TARGET_BOTTOM);
      m.mutable_target()->mutable_range()->set_mean(nearest);
      Fill(m.mutable_velocity(), inverse * sum, inverse * (stddev * stddev));
    }
    publisher.Publish(m);
  }
};

}  // namespace

std::shared_ptr<RaySensor> MakeDvl(const RaySensorSpec &spec) { return std::make_shared<Dvl>(spec); }

bool IsCustom(const sdf::Sensor &sensor, const char *type) {
  const auto e = sensor.Element();
  return e && e->HasAttribute("gz:type") && e->Get<std::string>("gz:type") == type;
}

}  // namespace robosim

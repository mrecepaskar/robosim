// The optical flow sensor of PX4's models (type "custom", gz:type "optical_flow"): how far the ground
// moves through a small camera that looks down. PX4 brings a plugin that finds it in images with OpenCV.
// Here it follows from the motion and the ground itself, so it needs no images; it also works where a
// real one would find nothing to hold on to, such as in the dark or above plain colours.
#include <cmath>
#include <cstring>
#include <optional>
#include <stdexcept>

#include <gz/math/Pose3.hh>
#include <gz/transport/Node.hh>
#include <gz/transport/TopicUtils.hh>

#include "messages.hpp"
#include "ray_sensors.hpp"

namespace robosim {
namespace {

using gz::math::Pose3d;
using gz::math::Vector3d;

struct FlowSensor : RaySensor {
  gz::transport::Node node;
  mutable gz::transport::Node::Publisher publisher;
  Pose3d eye;  // the camera, seen from the sensor
  double half = std::tan(0.733038 / 2), near = 0.1, far = 30;
  std::optional<Pose3d> before;
  int64_t before_time = 0;

  explicit FlowSensor(const RaySensorSpec &spec) : RaySensor(spec), eye(0, 0, 0, 0, M_PI / 2, 0) {
    // The camera beside it says where to look.
    const auto self = spec.sensor.Element();
    const auto link = self ? self->GetParent() : nullptr;
    for (auto s = link ? link->FindElement("sensor") : nullptr; s; s = s->GetNextElement("sensor")) {
      if (s->Get<std::string>("type") != "camera") continue;
      eye = spec.sensor.RawPose().Inverse() * s->Get<Pose3d>("pose", Pose3d::Zero).first;
      if (const auto camera = s->FindElement("camera")) {
        half = std::tan(camera->Get<double>("horizontal_fov", 0.733038).first / 2);
        if (const auto clip = camera->FindElement("clip")) near = clip->Get<double>("near", near).first, far = clip->Get<double>("far", far).first;
      }
      break;
    }
    std::string topic = gz::transport::TopicUtils::AsValidTopic(spec.sensor.Topic().empty() ? spec.scope + "/optical_flow" : spec.sensor.Topic());
    if (topic.empty()) throw std::runtime_error("not a valid sensor topic: " + spec.sensor.Topic());
    if (topic[0] != '/') topic = '/' + topic;
    publisher = node.Advertise(topic, "px4.msgs.OpticalFlow");
  }

  bool Wanted() const override { return publisher.HasConnections(); }

  void Scan(const RayView &view, const rs_pose &pose) override {
    const Pose3d now = Pose3d({pose.p[0], pose.p[1], pose.p[2]}, {pose.q[0], pose.q[1], pose.q[2], pose.q[3]}) * eye;
    const auto then = before;
    const int64_t passed = view.time - before_time;
    before = now, before_time = view.time;
    if (!then || passed <= 0 || passed > 500'000'000) return;
    constexpr int kGrid = 5;
    double right = 0, down = 0;
    int found = 0;
    for (int i = 0; i < kGrid * kGrid; ++i) {
      const double x = half * (2.0 * (i % kGrid) / (kGrid - 1) - 1) * 0.8, y = half * (2.0 * (i / kGrid) / (kGrid - 1) - 1) * 0.8;
      const Vector3d ray = Vector3d(1, -x, -y).Normalized(), d = now.Rot().RotateVector(ray);
      const auto &o = now.Pos();
      const double range = view.scene.Cast({o.X(), o.Y(), o.Z()}, {d.X(), d.Y(), d.Z()}, near, far);
      if (!std::isfinite(range)) continue;
      const Vector3d old = then->Rot().RotateVectorReverse(o + d * range - then->Pos());
      if (old.X() < near) continue;
      right += x + old.Y() / old.X(), down += y + old.Z() / old.X();
      ++found;
    }
    if (found) right /= found, down /= found;
    // The message of PX4 (gz_msgs/opticalflow.proto), written by hand: a second copy of
    // its description in one process would stop the program.
    std::string bytes;
    const auto number = [&](char tag, uint64_t v) {
      bytes += tag;
      for (; v > 127; v >>= 7) bytes += static_cast<char>(v | 128);
      bytes += static_cast<char>(v);
    };
    const auto real = [&](char tag, double v) {
      const auto f = static_cast<float>(v);
      bytes += tag;
      bytes.append(reinterpret_cast<const char *>(&f), 4);
    };
    number(0x08, static_cast<uint64_t>(view.time / 1000)), number(0x10, static_cast<uint64_t>(passed / 1000));
    real(0x1d, std::atan(right)), real(0x25, std::atan(down)), real(0x2d, 255.0 * found / (kGrid * kGrid));
    publisher.PublishRaw(bytes, "px4.msgs.OpticalFlow");
  }
};

}  // namespace

std::shared_ptr<RaySensor> MakeFlowSensor(const RaySensorSpec &spec) { return std::make_shared<FlowSensor>(spec); }
bool IsFlowSensor(const sdf::Sensor &sensor) {
  const auto e = sensor.Element();
  return e && e->HasAttribute("gz:type") && e->Get<std::string>("gz:type") == "optical_flow";
}

}  // namespace robosim

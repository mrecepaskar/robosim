// What the cameras that cast rays share: labels, boxes, heat and infrared light.
#pragma once

#include <cmath>
#include <stdexcept>
#include <string>

#include <gz/msgs/camera_info.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/transport/Node.hh>
#include <gz/transport/TopicUtils.hh>
#include <sdf/Camera.hh>

#include "camera.hpp"
#include "messages.hpp"
#include "ray_sensors.hpp"

namespace robosim {

inline std::string CameraTopic(const std::string &wanted) {
  std::string topic = gz::transport::TopicUtils::AsValidTopic(wanted);
  if (topic.empty()) throw std::runtime_error("not a valid camera topic: " + wanted);
  return topic[0] == '/' ? topic : '/' + topic;
}

// A pinhole camera whose pixels are rays: x forwards, y left, z up.
struct RayCamera : RaySensor {
  gz::transport::Node node;
  mutable gz::transport::Node::Publisher info;
  uint32_t width, height;
  double focal, near, far;
  std::string base;

  RayCamera(const RaySensorSpec &spec, const char *usual) : RaySensor(spec) {
    const sdf::Camera &lens = *spec.sensor.CameraSensor();
    width = lens.ImageWidth(), height = lens.ImageHeight();
    if (!width || !height || width > 16384 || height > 16384) throw std::runtime_error("the image has no valid size");
    focal = width / (2 * std::tan(lens.HorizontalFov().Radian() / 2));
    near = lens.NearClip(), far = lens.FarClip();
    base = CameraTopic(spec.sensor.Topic().empty() ? spec.scope + usual : spec.sensor.Topic());
    const std::string about = lens.CameraInfoTopic();
    // Two kinds of image lie below the topic of a segmentation camera, and so does its info.
    const bool below = spec.sensor.Type() == sdf::SensorType::SEGMENTATION_CAMERA;
    info = node.Advertise<gz::msgs::CameraInfo>(CameraTopic(!about.empty() ? about : (below ? base : base.substr(0, base.rfind('/'))) + "/camera_info"));
    if (!lens.OpticalFrameId().empty()) frame = lens.OpticalFrameId();
  }

  // Calls seen(pixel, visual, distance along the axis) for every pixel; visual 0 is the sky.
  template <typename F>
  void Look(const RayView &view, const rs_pose &pose, F &&seen) const {
    const Vec3 origin{pose.p[0], pose.p[1], pose.p[2]};
    const auto rotation = RotationOf(pose.q);
    InParts(size_t{width} * height, [&](size_t from, size_t to) {
      for (size_t i = from; i < to; ++i) {
        const double y = (width / 2.0 - (static_cast<double>(i % width) + 0.5)) / focal, z = (height / 2.0 - (static_cast<double>(i / width) + 0.5)) / focal;
        const double length = std::sqrt(1 + y * y + z * z);
        rs_id hit = 0;
        const double range = view.scene.Cast(origin, Rotate(rotation, {1 / length, y / length, z / length}), near * length, far * length, &hit);
        seen(i, std::isfinite(range) ? hit : 0, range / length);
      }
    });
  }

  void PublishImage(gz::transport::Node::Publisher &to, const std::string &data, gz::msgs::PixelFormatType format, int64_t time) const {
    gz::msgs::Image image;
    SetTime(image.mutable_header(), time);
    SetField(image.mutable_header(), "frame_id", frame);
    image.set_width(width), image.set_height(height), image.set_step(static_cast<uint32_t>(data.size() / height));
    image.set_pixel_format_type(format);
    image.set_data(data);
    to.Publish(image);
  }

  void PublishInfo(int64_t time) const {
    if (info.HasConnections()) info.Publish(PinholeInfo(frame, time, width, height, focal, focal, width / 2.0, height / 2.0, nullptr));
  }
};

}  // namespace robosim

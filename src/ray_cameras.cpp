// Cameras whose picture is no light: labels, boxes around labelled things, and heat.
// Topics, message types and number formats are those of Gazebo.
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <stdexcept>

#include <gz/msgs/annotated_axis_aligned_2d_box_v.pb.h>
#include <gz/msgs/annotated_oriented_3d_box_v.pb.h>
#include <gz/msgs/camera_info.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/transport/Node.hh>
#include <gz/transport/TopicUtils.hh>
#include <sdf/Camera.hh>

#include "messages.hpp"
#include "camera.hpp"
#include "ray_sensors.hpp"

namespace robosim {
namespace {

std::string Topic(const std::string &wanted) {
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
    base = Topic(spec.sensor.Topic().empty() ? spec.scope + usual : spec.sensor.Topic());
    const std::string about = lens.CameraInfoTopic();
    // Two kinds of image lie below the topic of a segmentation camera, and so does its info.
    const bool below = spec.sensor.Type() == sdf::SensorType::SEGMENTATION_CAMERA;
    info = node.Advertise<gz::msgs::CameraInfo>(Topic(!about.empty() ? about : (below ? base : base.substr(0, base.rfind('/'))) + "/camera_info"));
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

struct LabelCamera : RayCamera {
  enum { kLabels, kInstances, kVisible, kFull, kSolid } kind;
  mutable gz::transport::Node::Publisher labels, colored, boxes;

  explicit LabelCamera(const RaySensorSpec &spec)
      : RayCamera(spec, spec.sensor.Type() == sdf::SensorType::SEGMENTATION_CAMERA ? "/segmentation" : "/boundingbox") {
    const sdf::Camera &lens = *spec.sensor.CameraSensor();
    if (spec.sensor.Type() == sdf::SensorType::SEGMENTATION_CAMERA) {
      const std::string type = lens.HasSegmentationType() ? lens.SegmentationType() : "semantic";
      if (type != "semantic" && type != "instance" && type != "panoptic") throw std::runtime_error("unknown segmentation_type: " + type);
      kind = type == "semantic" ? kLabels : kInstances;
      labels = node.Advertise<gz::msgs::Image>(base + "/labels_map");
      colored = node.Advertise<gz::msgs::Image>(base + "/colored_map");
      return;
    }
    const std::string type = lens.HasBoundingBoxType() ? lens.BoundingBoxType() : "2d";
    if (type == "3d") kind = kSolid;
    else if (type == "full_2d" || type == "full_box_2d") kind = kFull;
    else if (type == "2d" || type == "visible_2d" || type == "visible_box_2d") kind = kVisible;
    else throw std::runtime_error("unknown box_type: " + type);
    if (kind == kSolid) boxes = node.Advertise<gz::msgs::AnnotatedOriented3DBox_V>(base);
    else boxes = node.Advertise<gz::msgs::AnnotatedAxisAligned2DBox_V>(base);
  }

  bool Wanted() const override { return labels.HasConnections() || colored.HasConnections() || boxes.HasConnections() || info.HasConnections(); }

  void Scan(const RayView &view, const rs_pose &pose) override {
    std::vector<const Mark *> seen(size_t{width} * height);
    Look(view, pose, [&](size_t i, rs_id visual, double) {
      const Mark *mark = visual ? &view.marks.Of(visual) : nullptr;
      seen[i] = mark && mark->label ? mark : nullptr;
    });
    if (kind == kLabels || kind == kInstances) PublishMaps(seen, view.time);
    else PublishBoxes(seen, view, pose);
    PublishInfo(view.time);
  }

  void PublishMaps(const std::vector<const Mark *> &seen, int64_t time) {
    std::string map(seen.size() * 3, '\0'), paint(seen.size() * 3, '\0');
    for (size_t i = 0; i < seen.size(); ++i) {
      if (!seen[i]) continue;
      const auto label = static_cast<char>(seen[i]->label);
      const uint32_t n = seen[i]->instance;
      if (kind == kLabels) map[3 * i] = map[3 * i + 1] = map[3 * i + 2] = label;
      else map[3 * i] = static_cast<char>(n & 255), map[3 * i + 1] = static_cast<char>(n >> 8 & 255), map[3 * i + 2] = label;
      // A colour of its own for every number, and always the same one.
      uint32_t h = (seen[i]->label + (kind == kLabels ? 0 : n * 256)) * 2654435761u;
      h ^= h >> 15, h *= 2246822519u, h ^= h >> 13;
      for (int k = 0; k < 3; ++k) paint[3 * i + k] = static_cast<char>(55 + (h >> (8 * k) & 255) * 200 / 255);
    }
    if (labels.HasConnections()) PublishImage(labels, map, gz::msgs::PixelFormatType::RGB_INT8, time);
    if (colored.HasConnections()) PublishImage(colored, paint, gz::msgs::PixelFormatType::RGB_INT8, time);
  }

  void PublishBoxes(const std::vector<const Mark *> &seen, const RayView &view, const rs_pose &pose) {
    struct Edges {
      double left = std::numeric_limits<double>::infinity(), top = left, right = -left, bottom = -left;
      uint8_t label = 0;
      void Add(double u, double v) { left = std::min(left, u), right = std::max(right, u), top = std::min(top, v), bottom = std::max(bottom, v); }
    };
    std::map<rs_id, Edges> found;  // by the labelled entity
    for (size_t i = 0; i < seen.size(); ++i)
      if (seen[i]) {
        Edges &e = found[seen[i]->owner];
        e.label = seen[i]->label;
        e.Add(static_cast<double>(i % width), static_cast<double>(i / width));
      }
    const auto stamp = [&](auto &message) {
      SetTime(message.mutable_header(), view.time);
      SetField(message.mutable_header(), "frame_id", frame);
    };
    const auto rotation = RotationOf(pose.q);
    const std::array<double, 9> inverse{rotation[0], rotation[3], rotation[6], rotation[1], rotation[4], rotation[7], rotation[2], rotation[5], rotation[8]};
    const auto outline = [&](rs_id owner) {
      std::vector<Vec3> all;
      for (size_t k = 0; k < view.marks.visuals.size(); ++k)
        if (view.marks.marks[k].owner == owner) {
          const auto part = view.scene.Outline(view.marks.visuals[k].id);
          all.insert(all.end(), part.begin(), part.end());
        }
      return all;
    };
    if (kind != kSolid) {
      gz::msgs::AnnotatedAxisAligned2DBox_V out;
      stamp(out);
      for (auto &[owner, e] : found) {
        if (kind == kFull) {  // with what other things hide, inside the image
          const uint8_t label = e.label;
          e = Edges(), e.label = label;
          for (const Vec3 &p : outline(owner)) {
            const Vec3 q = Rotate(inverse, {p[0] - pose.p[0], p[1] - pose.p[1], p[2] - pose.p[2]});
            if (q[0] < near) continue;
            e.Add(std::clamp(width / 2.0 - focal * q[1] / q[0], 0.0, width - 1.0), std::clamp(height / 2.0 - focal * q[2] / q[0], 0.0, height - 1.0));
          }
        }
        auto *box = out.add_annotated_box();
        box->set_label(e.label);
        box->mutable_box()->mutable_min_corner()->set_x(e.left), box->mutable_box()->mutable_min_corner()->set_y(e.top);
        box->mutable_box()->mutable_max_corner()->set_x(e.right), box->mutable_box()->mutable_max_corner()->set_y(e.bottom);
      }
      boxes.Publish(out);
      return;
    }
    gz::msgs::AnnotatedOriented3DBox_V out;
    stamp(out);
    for (const auto &[owner, e] : found) {
      const rs_pose *at = nullptr;
      for (const auto &p : view.poses)
        if (p.id == owner) at = &p.pose;
      if (!at) continue;
      // The box stands along the axes of the labelled entity.
      const auto r = RotationOf(at->q);
      const std::array<double, 9> back{r[0], r[3], r[6], r[1], r[4], r[7], r[2], r[5], r[8]};
      Box3 local;
      for (const Vec3 &p : outline(owner)) local.Add(Rotate(back, {p[0] - at->p[0], p[1] - at->p[1], p[2] - at->p[2]}));
      if (!(local.lo[0] <= local.hi[0])) continue;
      Vec3 middle = Rotate(r, {(local.lo[0] + local.hi[0]) / 2, (local.lo[1] + local.hi[1]) / 2, (local.lo[2] + local.hi[2]) / 2});
      for (int k = 0; k < 3; ++k) middle[k] += at->p[k] - pose.p[k];
      const Vec3 c = Rotate(inverse, middle);
      // In the frame of a picture: x right, y up, z towards the viewer.
      const gz::math::Quaterniond eye(pose.q[0], pose.q[1], pose.q[2], pose.q[3]), body(at->q[0], at->q[1], at->q[2], at->q[3]);
      const gz::math::Quaterniond q = gz::math::Quaterniond(-0.5, 0.5, -0.5, -0.5) * eye.Inverse() * body;
      auto *item = out.add_annotated_box();
      item->set_label(e.label);
      auto *box = item->mutable_box();
      box->mutable_center()->set_x(-c[1]), box->mutable_center()->set_y(c[2]), box->mutable_center()->set_z(-c[0]);
      box->mutable_orientation()->set_w(q.W()), box->mutable_orientation()->set_x(q.X()), box->mutable_orientation()->set_y(q.Y()), box->mutable_orientation()->set_z(q.Z());
      box->mutable_boxsize()->set_x(local.hi[0] - local.lo[0]), box->mutable_boxsize()->set_y(local.hi[1] - local.lo[1]), box->mutable_boxsize()->set_z(local.hi[2] - local.lo[2]);
    }
    boxes.Publish(out);
  }
};

// Every visual has one temperature; the air fills the rest. A pixel counts steps of kelvin.
struct ThermalCamera : RayCamera {
  mutable gz::transport::Node::Publisher image;
  bool wide;
  double resolution;

  explicit ThermalCamera(const RaySensorSpec &spec) : RayCamera(spec, "/image") {
    const auto format = spec.sensor.CameraSensor()->PixelFormat();
    wide = format != sdf::PixelFormatType::L_INT8;
    resolution = spec.resolution > 0 ? spec.resolution : wide ? 0.01 : 3.0;
    image = node.Advertise<gz::msgs::Image>(base);
  }

  bool Wanted() const override { return image.HasConnections() || info.HasConnections(); }

  void Scan(const RayView &view, const rs_pose &pose) override {
    std::string data(size_t{width} * height * (wide ? 2 : 1), '\0');
    const double around = view.air.kelvin > 0 ? view.air.kelvin - view.air.lapse * pose.p[2] : view.marks.temperature;
    Look(view, pose, [&](size_t i, rs_id visual, double) {
      double kelvin = visual ? view.marks.Of(visual).temperature : 0;
      if (kelvin <= 0) kelvin = around;
      const auto value = static_cast<uint16_t>(std::clamp(std::round(kelvin / resolution), 0.0, wide ? 65535.0 : 255.0));
      if (wide) std::memcpy(&data[2 * i], &value, 2);
      else data[i] = static_cast<char>(value);
    });
    PublishImage(image, data, wide ? gz::msgs::PixelFormatType::L_INT16 : gz::msgs::PixelFormatType::L_INT8, view.time);
    PublishInfo(view.time);
  }
};

}  // namespace

std::shared_ptr<RaySensor> MakeLabelCamera(const RaySensorSpec &spec) { return std::make_shared<LabelCamera>(spec); }
std::shared_ptr<RaySensor> MakeThermalCamera(const RaySensorSpec &spec) { return std::make_shared<ThermalCamera>(spec); }

}  // namespace robosim

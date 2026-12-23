#include "camera.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>

#include <gz/msgs/image.pb.h>
#include <gz/msgs/pointcloud_packed.pb.h>
#include <gz/transport/TopicUtils.hh>
#include <sdf/Camera.hh>
#include <sdf/Noise.hh>

#include "messages.hpp"

namespace robosim {

gz::msgs::CameraInfo PinholeInfo(const std::string &frame, int64_t time, uint32_t width, uint32_t height, double fx, double fy, double cx,
                                 double cy, const double *distortion) {
  gz::msgs::CameraInfo m;
  SetTime(m.mutable_header(), time);
  SetField(m.mutable_header(), "frame_id", frame);
  m.set_width(width), m.set_height(height);
  m.mutable_distortion()->set_model(gz::msgs::CameraInfo::Distortion::PLUMB_BOB);
  for (int i = 0; i < 5; ++i) m.mutable_distortion()->add_k(distortion ? distortion[i] : 0);
  for (double v : {fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0}) m.mutable_intrinsics()->add_k(v);
  for (double v : {fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0}) m.mutable_projection()->add_p(v);
  for (int i = 0; i < 9; ++i) m.add_rectification_matrix(i % 4 == 0);
  return m;
}

Lens::Lens(const sdf::Camera &c) : width(c.ImageWidth()), height(c.ImageHeight()) {
  if (!width || !height || width > 16384 || height > 16384) throw std::runtime_error("the image has no valid size");
  drawn_width = width, drawn_height = height, drawn_fov = c.HorizontalFov().Radian();
  if (!(drawn_fov > 0 && drawn_fov < 3.1)) throw std::runtime_error("horizontal_fov must lie between 0 and 3.1");
  fx = fy = width / (2 * std::tan(drawn_fov / 2)), cx = width / 2.0, cy = height / 2.0;
  const double plain = fx;
  if (c.HasLensIntrinsics() && c.LensIntrinsicsFx() > 0 && c.LensIntrinsicsFy() > 0)
    fx = c.LensIntrinsicsFx(), fy = c.LensIntrinsicsFy(), cx = c.LensIntrinsicsCx(), cy = c.LensIntrinsicsCy();
  const double k[5] = {c.DistortionK1(), c.DistortionK2(), c.DistortionP1(), c.DistortionP2(), c.DistortionK3()};
  std::copy(k, k + 5, distortion);
  perfect_ = std::all_of(k, k + 5, [](double v) { return v == 0; }) && std::fabs(fx - plain) < 1e-3 && std::fabs(fy - plain) < 1e-3 &&
             std::fabs(cx - width / 2.0) < 1e-6 && std::fabs(cy - height / 2.0) < 1e-6;

  // Turns the distortion around: which straight ray ends in this pixel?
  const auto bend = [&](double x, double y, double &bx, double &by) {
    const double r = x * x + y * y, f = 1 + r * (k[0] + r * (k[1] + r * k[4]));
    bx = x * f + 2 * k[2] * x * y + k[3] * (r + 2 * x * x), by = y * f + k[2] * (r + 2 * y * y) + 2 * k[3] * x * y;
    return 1 + r * (3 * k[0] + r * (5 * k[1] + r * 7 * k[4])) > 0;  // beyond that the lens folds back
  };
  rays_.resize(size_t{width} * height);
  double wide = 0, tall = 0;
  constexpr double kSteep = 11.4;  // 85 degrees off the axis
  for (size_t i = 0; i < rays_.size(); ++i) {
    const double u = (static_cast<double>(i % width) + 0.5 - cx) / fx, v = (static_cast<double>(i / width) + 0.5 - cy) / fy;
    double x = u, y = v;
    bool found = perfect_;
    for (int step = 0; step < 60 && !found; ++step) {  // Newton, with the slope measured
      double bx, by, ax, ay, dx, dy;
      const bool good = bend(x, y, bx, by);
      const double ex = u - bx, ey = v - by;
      if (std::fabs(ex) + std::fabs(ey) < 1e-9) {
        found = good;
        break;
      }
      constexpr double h = 1e-5;
      bend(x + h, y, ax, ay), bend(x, y + h, dx, dy);
      const double a = (ax - bx) / h, b = (dx - bx) / h, c1 = (ay - by) / h, d = (dy - by) / h, det = a * d - b * c1;
      if (!(std::fabs(det) > 1e-9)) break;
      x += std::clamp((d * ex - b * ey) / det, -0.5, 0.5), y += std::clamp((a * ey - c1 * ex) / det, -0.5, 0.5);
    }
    found &= std::fabs(x) < kSteep && std::fabs(y) < kSteep;
    rays_[i] = {static_cast<float>(x), static_cast<float>(y), found ? 0.0f : -1.0f, 0};
    if (found) wide = std::max(wide, std::fabs(x)), tall = std::max(tall, std::fabs(y));
  }
  if (perfect_) return;
  // As sharp as the real image in its middle, but not larger than a graphics card likes.
  double focal = std::max(fx, fy);
  focal = std::min({focal, 4090 / (2 * wide), 4090 / (2 * tall)});
  drawn_width = static_cast<uint32_t>(std::ceil(2 * focal * wide)) + 2, drawn_height = static_cast<uint32_t>(std::ceil(2 * focal * tall)) + 2;
  drawn_fov = 2 * std::atan(drawn_width / (2 * focal));
  for (Ray &r : rays_)
    if (r.u >= 0) r.u = static_cast<float>(drawn_width / 2.0 + focal * r.x - 0.5), r.v = static_cast<float>(drawn_height / 2.0 + focal * r.y - 0.5);
}

CameraTopics::CameraTopics(const rs_camera &c, const sdf::Sensor &sensor, const std::string &scope, const std::string &tf_name)
    : camera(c), lens_(*sensor.CameraSensor()), random_(static_cast<uint32_t>(c.id) + 1) {
  const sdf::Camera &settings = *sensor.CameraSensor();
  camera.width = lens_.drawn_width, camera.height = lens_.drawn_height, camera.horizontal_fov = lens_.drawn_fov;
  camera.near_clip = settings.NearClip(), camera.far_clip = settings.FarClip();
  camera.depth_near = settings.HasDepthNearClip() ? settings.DepthNearClip() : camera.near_clip;
  camera.depth_far = settings.HasDepthFarClip() ? settings.DepthFarClip() : camera.far_clip;
  camera.update_rate = sensor.UpdateRate();

  const bool both = c.color && c.depth;
  const char *own = c.color ? "/image" : "/depth_image";
  const std::string base = sensor.Topic();
  std::string first = both ? (base.empty() ? scope : base) + "/image" : (base.empty() ? scope + own : base);
  first = gz::transport::TopicUtils::AsValidTopic(first);
  if (first.empty()) throw std::runtime_error("not a valid camera topic: " + base);
  if (first[0] != '/') first = '/' + first;
  std::snprintf(camera.topic, sizeof camera.topic, "%s", first.c_str());
  const std::string folder = first.substr(0, first.rfind('/') + 1);
  std::string about = gz::transport::TopicUtils::AsValidTopic(settings.CameraInfoTopic());
  if (about.empty()) about = folder + "camera_info";
  if (c.color) color_ = node_.Advertise<gz::msgs::Image>(first);
  if (c.depth) depth_ = node_.Advertise<gz::msgs::Image>(both ? folder + "depth_image" : first);
  if (c.depth) points_ = node_.Advertise<gz::msgs::PointCloudPacked>(both ? folder + "points" : first + "/points");
  info_ = node_.Advertise<gz::msgs::CameraInfo>(about);
  frame_ = settings.OpticalFrameId();
  if (frame_.empty()) frame_ = SensorFrame(sensor, tf_name);

  switch (settings.PixelFormat()) {
    case sdf::PixelFormatType::L_INT8: format_ = gz::msgs::PixelFormatType::L_INT8; break;
    case sdf::PixelFormatType::L_INT16: format_ = gz::msgs::PixelFormatType::L_INT16; break;
    case sdf::PixelFormatType::BGR_INT8: format_ = gz::msgs::PixelFormatType::BGR_INT8; break;
    default: format_ = gz::msgs::PixelFormatType::RGB_INT8;
  }
  if (const sdf::Noise &noise = settings.ImageNoise(); noise.Type() != sdf::NoiseType::NONE)
    noise_mean_ = noise.Mean(), noise_deviation_ = noise.StdDev();
  if (noise_deviation_ > 0) {
    std::normal_distribution<float> normal;
    normal_.resize(1 << 16);
    for (float &v : normal_) v = normal(random_);
  }
}

bool CameraTopics::Wanted() const {
  return (camera.color && color_.HasConnections()) || (camera.depth && (depth_.HasConnections() || points_.HasConnections())) ||
         info_.HasConnections();
}

float CameraTopics::Noise() {
  const float normal = normal_.empty() ? 0 : normal_[random_() >> 7 & 0xffff];
  return static_cast<float>(noise_mean_ + noise_deviation_ * normal);
}

void CameraTopics::Publish(rs_image_format format, int64_t time, const void *pixels, size_t size) {
  const bool is_color = format == RS_IMAGE_RGB8;
  if (!is_color && format != RS_IMAGE_DEPTH32F) throw std::runtime_error("unknown image format");
  if (!(is_color ? camera.color : camera.depth)) throw std::runtime_error("the camera does not make this kind of image");
  const uint32_t from_width = camera.width, from_height = camera.height;
  if (size != size_t{from_width} * (is_color ? 3 : 4) * from_height) throw std::runtime_error("the image has the wrong size");

  std::lock_guard lock(mutex_);
  const size_t count = size_t{lens_.width} * lens_.height;
  const bool noisy = (noise_deviation_ > 0 || noise_mean_ != 0) && is_color == (camera.color != 0);
  std::vector<uint8_t> color;
  std::vector<float> depth;
  if (is_color) {
    const auto *in = static_cast<const uint8_t *>(pixels);
    if (lens_.Perfect()) {
      color.assign(in, in + size);
    } else {
      color.resize(3 * count);
      for (size_t i = 0; i < count; ++i) {
        const auto &r = lens_.Rays()[i];
        if (r.u < 0) continue;
        const auto x = std::min(static_cast<uint32_t>(r.u), from_width - 2), y = std::min(static_cast<uint32_t>(std::max(r.v, 0.0f)), from_height - 2);
        const float a = std::clamp(r.u - static_cast<float>(x), 0.0f, 1.0f), b = std::clamp(r.v - static_cast<float>(y), 0.0f, 1.0f);
        const uint8_t *p = in + 3 * (size_t{y} * from_width + x), *q = p + 3 * size_t{from_width};
        for (int k = 0; k < 3; ++k)
          color[3 * i + k] = static_cast<uint8_t>((p[k] * (1 - a) + p[k + 3] * a) * (1 - b) + (q[k] * (1 - a) + q[k + 3] * a) * b + 0.5f);
      }
    }
    if (noisy) {
      // A grey sensor has one noise per pixel, a colour sensor one per colour.
      const size_t same = format_ == gz::msgs::PixelFormatType::L_INT8 || format_ == gz::msgs::PixelFormatType::L_INT16 ? 3 : 1;
      float noise = 0;
      for (size_t i = 0; i < color.size(); ++i) {
        if (i % same == 0) noise = 255 * Noise() + 0.5f;
        color[i] = static_cast<uint8_t>(std::clamp(static_cast<float>(color[i]) + noise, 0.0f, 255.0f));
      }
    }
  } else {
    const auto *in = static_cast<const uint8_t *>(pixels);
    depth.assign(count, std::numeric_limits<float>::infinity());
    for (size_t i = 0; i < count; ++i) {
      size_t at = i;
      if (!lens_.Perfect()) {
        const auto &r = lens_.Rays()[i];
        if (r.u < 0) continue;
        // Never a mean of two depths: that would be a point in the empty space between them.
        at = std::min(static_cast<size_t>(std::max(r.v, 0.0f) + 0.5f), size_t{from_height} - 1) * from_width +
             std::min(static_cast<size_t>(r.u + 0.5f), size_t{from_width} - 1);
      }
      std::memcpy(&depth[i], in + 4 * at, 4);
      if (noisy && std::isfinite(depth[i])) depth[i] = std::clamp(depth[i] + Noise(), static_cast<float>(camera.depth_near), static_cast<float>(camera.depth_far));
    }
  }

  auto &publisher = is_color ? color_ : depth_;
  if (publisher.HasConnections()) {
    gz::msgs::Image image;
    SetTime(image.mutable_header(), time);
    SetField(image.mutable_header(), "frame_id", frame_);
    SetField(image.mutable_header(), "seq", std::to_string(sequence_++));
    image.set_width(lens_.width), image.set_height(lens_.height);
    if (!is_color) {
      image.set_step(lens_.width * 4);
      image.set_pixel_format_type(gz::msgs::PixelFormatType::R_FLOAT32);
      image.set_data(depth.data(), 4 * count);
    } else {
      const bool grey8 = format_ == gz::msgs::PixelFormatType::L_INT8, grey16 = format_ == gz::msgs::PixelFormatType::L_INT16;
      image.set_step(lens_.width * (grey8 ? 1 : grey16 ? 2 : 3));
      image.set_pixel_format_type(static_cast<gz::msgs::PixelFormatType>(format_));
      if (format_ == gz::msgs::PixelFormatType::RGB_INT8) {
        image.set_data(color.data(), color.size());
      } else {
        std::string &out = *image.mutable_data();
        out.resize(size_t{image.step()} * lens_.height);
        for (size_t i = 0; i < count; ++i) {
          const uint8_t *p = &color[3 * i];
          if (!grey8 && !grey16) {
            for (int k = 0; k < 3; ++k) out[3 * i + k] = static_cast<char>(p[2 - k]);
            continue;
          }
          const double grey = 0.299 * p[0] + 0.587 * p[1] + 0.114 * p[2];
          if (grey8) out[i] = static_cast<char>(std::lround(grey));
          const auto fine = static_cast<uint16_t>(std::lround(grey * 257));
          if (grey16) std::memcpy(&out[2 * i], &fine, 2);
        }
      }
    }
    publisher.Publish(image);
  }
  if ((is_color || !camera.color) && info_.HasConnections())
    info_.Publish(PinholeInfo(frame_, time, lens_.width, lens_.height, lens_.fx, lens_.fy, lens_.cx, lens_.cy, lens_.distortion));

  if (!camera.depth || !points_.HasConnections()) return;
  if (is_color) last_color_ = std::move(color), color_time_ = time;
  else last_depth_ = std::move(depth), depth_time_ = time;
  if (depth_time_ == time && (!camera.color || color_time_ == time)) PublishPoints(time);
}

void CameraTopics::PublishPoints(int64_t time) {
  constexpr uint32_t kSize = 24;  // as Gazebo lays them out
  using Field = gz::msgs::PointCloudPacked::Field;
  gz::msgs::PointCloudPacked m;
  SetTime(m.mutable_header(), time);
  SetField(m.mutable_header(), "frame_id", frame_);
  uint32_t offset = 0;
  for (const char *name : {"x", "y", "z", "rgb"}) {
    auto *f = m.add_field();
    f->set_name(name), f->set_offset(offset == 12 ? 16 : offset), f->set_datatype(Field::FLOAT32), f->set_count(1);
    offset += 4;
  }
  m.set_width(lens_.width), m.set_height(lens_.height), m.set_point_step(kSize), m.set_row_step(kSize * lens_.width);
  m.set_is_dense(false);
  std::string &data = *m.mutable_data();
  data.assign(last_depth_.size() * kSize, '\0');
  for (size_t i = 0; i < last_depth_.size(); ++i) {
    const auto &r = lens_.Rays()[i];
    const float d = last_depth_[i], none = std::numeric_limits<float>::infinity();
    const bool there = std::isfinite(d);
    const float p[3] = {there ? d : none, there ? -r.x * d : none, there ? -r.y * d : none};  // x forwards, y left, z up
    std::memcpy(&data[i * kSize], p, sizeof p);
    for (int k = 0; k < 3; ++k) data[i * kSize + 16 + k] = static_cast<char>(camera.color ? last_color_[3 * i + 2 - k] : 200);
  }
  points_.Publish(m);
}

}  // namespace robosim

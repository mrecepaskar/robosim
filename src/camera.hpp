// The cameras that the host draws: their lens, their noise and their topics.
#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <vector>

#include <gz/msgs/camera_info.pb.h>
#include <gz/transport/Node.hh>
#include <sdf/Sensor.hh>

#include "robosim/core.h"

namespace robosim {

/// `distortion`: k1, k2, p1, p2, k3 as in OpenCV and ROS, or NULL.
gz::msgs::CameraInfo PinholeInfo(const std::string &frame, int64_t time, uint32_t width, uint32_t height, double fx, double fy, double cx,
                                 double cy, const double *distortion);

/// Where the light of each pixel comes from. The host only draws perfect pinhole images; this makes
/// the image of the real lens out of a larger one.
class Lens {
 public:
  Lens(const sdf::Camera &camera);
  bool Perfect() const { return perfect_; }  // the drawn image is the image
  uint32_t width, height;
  double fx, fy, cx, cy;
  double distortion[5] = {};  // k1, k2, p1, p2, k3
  // The image to draw.
  uint32_t drawn_width, drawn_height;
  double drawn_fov;

  struct Ray {
    float x, y;  // right and down at one metre before the lens
    float u, v;  // in the drawn image; negative: nothing there
  };
  const std::vector<Ray> &Rays() const { return rays_; }

 private:
  bool perfect_ = true;
  std::vector<Ray> rays_;
};

/// Topic names follow gz-sim, so existing bridges keep working.
class CameraTopics {
 public:
  /// `c` says which images the camera makes; the rest of it is filled in.
  CameraTopics(const rs_camera &c, const sdf::Sensor &sensor, const std::string &scope, const std::string &tf_name);
  bool Wanted() const;
  void Publish(rs_image_format format, int64_t time, const void *pixels, size_t size);
  rs_camera camera;  // what the host has to draw

 private:
  void PublishPoints(int64_t time);
  float Noise();
  Lens lens_;
  std::string frame_;
  gz::transport::Node node_;  // one each: a node cannot advertise the same topic twice
  mutable gz::transport::Node::Publisher color_, depth_, info_, points_;
  std::atomic<uint32_t> sequence_{0};
  int32_t format_;  // of the colour image, gz::msgs::PixelFormatType
  double noise_mean_ = 0, noise_deviation_ = 0;
  std::mutex mutex_;  // for all below
  std::vector<float> normal_;  // random numbers, made once
  std::minstd_rand random_;
  // For the point cloud, which needs both images of the same time.
  int64_t color_time_ = -1, depth_time_ = -1;
  std::vector<uint8_t> last_color_;
  std::vector<float> last_depth_;
};

}  // namespace robosim

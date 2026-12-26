// The cameras that the host draws: their lens, their noise and their topics.
#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <vector>

#include <gz/msgs/camera_info.pb.h>
#include <gz/transport/Node.hh>
#include <sdf/Camera.hh>
#include <sdf/Sensor.hh>

#include "drops.hpp"
#include "optics.hpp"
#include "ray_sensors.hpp"
#include "robosim/core.h"
#include "video.hpp"
#include "words.hpp"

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

/// A lens that sees too much for one flat image, such as a fisheye. The host draws sides of a cube.
class WideLens {
 public:
  explicit WideLens(const sdf::Camera &camera);
  uint32_t side_width;
  double side_fov;
  std::vector<std::array<double, 4>> sides;  // quaternions
  struct Ray {
    float u, v;   // in the side's image
    int8_t side;  // -1: beyond the lens
  };
  std::vector<Ray> rays;
  // r = focal * (t + k1 t^3 + k2 t^5 + k3 t^7 + k4 t^9), pixels, at an angle t off the axis.
  double focal, k[4];
};

/// How a camera sees, for those who compute what is in its pictures.
struct CameraLook {
  uint32_t width = 0, height = 0;
  bool wide = false;                       // OpenCV's fisheye model, else its usual one
  double fx = 0, fy = 0, cx = 0, cy = 0;
  std::vector<double> distortion;
  double near = 0, far = 0;
  std::vector<std::array<float, 3>> rays;  // unit vectors, x forwards, y left, z up; 0, 0, 0 where the lens sees nothing
};

/// What is in the air before a depth camera when it makes an image.
struct Haze {
  rs_pose pose;  // of the camera
  Air air;
  std::shared_ptr<const Smoke> smoke;  // or null
  const RayScene *scene;               // for the roofs that keep drops off
};

/// Topic names follow gz-sim, so existing bridges keep working.
class CameraTopics {
 public:
  /// `c` says which images the camera makes; the rest of it is filled in.
  CameraTopics(const rs_camera &c, const sdf::Sensor &sensor, const std::string &scope, const std::string &tf_name, VideoHub *video = nullptr);
  bool Wanted() const;
  void Publish(rs_image_format format, int64_t time, const void *pixels, size_t size, std::vector<uint8_t> *taken = nullptr, const Haze *haze = nullptr);
  void PublishSide(uint32_t side, int64_t time, const void *rgb, size_t size, std::vector<uint8_t> *taken = nullptr);
  std::shared_ptr<const CameraLook> Look();
  // Whether rain leaves drops on its glass, and what meets that until the next colour picture.
  bool Glass() const { return gets_wet_; }
  void Wet(const Wetting &now);
  // Whether its rows are read one after the other, and how it turns meanwhile.
  bool Rolls() const { return rolls_; }
  void Turn(const Turning &now);
  /// "fov=40 k1=-0.2 f_number=1.8": the angle, the lens and its faults. Without words it only tells. docs/camera.md.
  std::string Tell(const std::vector<Word> &words);
  const std::string &Name() const { return name_; }  // MODEL/SENSOR
  rs_camera Camera() const;
  rs_camera camera;  // what the host has to draw; from other threads use Camera()

 private:
  void Blur(const Haze &haze, int64_t time, const CameraLook &look, std::vector<float> &depth) const;
  void PutGlass(double mm);
  void Finish(bool is_color, int64_t time, std::vector<uint8_t> &&color, std::vector<float> &&depth, std::vector<uint8_t> *taken);
  void PublishPoints(int64_t time);
  gz::msgs::CameraInfo Info(int64_t time) const;
  float Noise();
  void ShowHost();  // the settings that the host follows
  sdf::Camera settings_;
  const double usual_fov_;
  sdf::Camera own_;  // as the model says, like the next
  Optics own_optics_;
  GlassAndSensor glass_;
  std::atomic<bool> rolls_{false};
  Turning turning_{};
  std::pair<uint32_t, uint32_t> before_{};  // the size of the pictures before the last change
  Lens lens_;
  std::string name_;
  std::shared_ptr<VideoTap> video_;  // of the colours
  std::unique_ptr<WideLens> wide_;
  bool triggered_ = false;  // makes images only when told to
  mutable std::atomic<bool> pulled_{false};
  std::string frame_;
  gz::transport::Node node_;  // one each: a node cannot advertise the same topic twice
  mutable gz::transport::Node::Publisher color_, depth_, info_, points_;
  std::atomic<uint32_t> sequence_{0};
  int32_t format_;  // of the colour image, gz::msgs::PixelFormatType
  double noise_mean_ = 0, noise_deviation_ = 0;
  mutable std::mutex mutex_;  // for all below, the lens and the settings
  std::unique_ptr<LensDrops> drops_;  // on the glass, or the ice that somebody asked for
  double glass_mm_ = 0, own_glass_mm_ = 0;
  std::atomic<bool> gets_wet_{false};
  Wetting wetting_;
  std::shared_ptr<const CameraLook> look_;  // made when somebody asks
  // Images of sides that wait for the others of their time.
  std::map<int64_t, std::vector<std::vector<uint8_t>>> rounds_;
  std::vector<float> normal_;  // random numbers, made once
  std::minstd_rand random_;
  // For the point cloud, which needs both images of the same time.
  int64_t color_time_ = -1, depth_time_ = -1;
  std::vector<uint8_t> last_color_;
  std::vector<float> last_depth_;
};

/// "MODEL/SENSOR" out of the scoped name of a sensor.
std::string ShortName(const std::string &scope);

/// Starts what `<robosim:stream to="..." codec="..."/>` in the camera of a model asks for.
void StreamAsAsked(const sdf::Camera &camera, VideoHub &video, const std::string &name);

}  // namespace robosim

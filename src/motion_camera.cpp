// Dense optical flow without estimating it (type "custom", gz:type "motion_camera"): for every pixel how far what it shows has moved in the image
// since the picture before, and how far away it is. For training and for judging programs that find the flow in pictures.
//
// The image is RGB_FLOAT32 (in ROS 32FC3): pixels to the right, pixels down, metres along the axis. What pixel (x, y) shows was at
// (x - right, y - down) in the picture before. The sky is infinitely far away; it moves when the camera turns. Limbs of walking people
// move with the body.
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <unordered_map>

#include "ray_camera.hpp"

namespace robosim {
namespace {

RaySensorSpec Eyes(const RaySensorSpec &spec) {
  RaySensorSpec out = spec;
  const auto e = spec.sensor.Element();
  if (!e || !e->HasElement("camera")) throw std::runtime_error("a motion camera needs the element camera");
  sdf::Camera lens;
  if (const auto errors = lens.Load(e->GetElement("camera")); !errors.empty()) throw std::runtime_error(errors.front().Message());
  out.sensor.SetType(sdf::SensorType::CAMERA);
  out.sensor.SetCameraSensor(lens);
  if (!(out.sensor.UpdateRate() > 0)) out.sensor.SetUpdateRate(30);
  return out;
}

// The colours of Baker and others, "A database and evaluation methodology for optical flow": the way is the hue, the speed how strong it is.
std::array<uint8_t, 3> Wheel(double right, double down) {
  const double strong = std::min(std::hypot(right, down), 1.0), hue = std::atan2(down, right) / M_PI * 3 + 6;
  std::array<uint8_t, 3> out;
  for (int c = 0; c < 3; ++c) {
    const double at = std::fmod(hue + 6 - 2 * c, 6), full = std::clamp(std::fabs(at - 3) - 1, 0.0, 1.0);
    out[c] = static_cast<uint8_t>(255 * (1 - strong * (1 - full)) + 0.5);
  }
  return out;
}

struct MotionCamera : RayCamera {
  std::unordered_map<rs_id, rs_pose> before;
  rs_pose eye_before{};
  int64_t time_before = -1;
  double full = 0;  // pixels that are drawn with the strongest colour, follows the scene
  std::shared_ptr<VideoTap> video;
  mutable gz::transport::Node::Publisher flow, colored;

  explicit MotionCamera(const RaySensorSpec &spec) : RayCamera(Eyes(spec), "/flow") {
    flow = node.Advertise<gz::msgs::Image>(base);
    colored = node.Advertise<gz::msgs::Image>(base + "/colored");
    if (spec.video) video = spec.video->Tap(PlainName(ShortName(spec.scope)), width, height, spec.sensor.UpdateRate(), spec.id);
  }

  bool Wanted() const override { return flow.HasConnections() || colored.HasConnections() || info.HasConnections() || (video && video->Wanted()); }

  void Scan(const RayView &view, const rs_pose &pose) override {
    const auto then = std::move(before);
    const rs_pose eye = eye_before;
    const bool first = time_before < 0 || view.time <= time_before;
    before.clear();
    for (const auto &p : view.poses) before.emplace(p.id, p.pose);
    eye_before = pose, time_before = view.time;
    PublishInfo(view.time);
    if (first) return;

    const auto back = [](const std::array<double, 9> &r, const Vec3 &v) {  // the other way round
      return Vec3{r[0] * v[0] + r[3] * v[1] + r[6] * v[2], r[1] * v[0] + r[4] * v[1] + r[7] * v[2], r[2] * v[0] + r[5] * v[1] + r[8] * v[2]};
    };
    struct Move {
      std::array<double, 9> now, old;
      Vec3 from, to;
    };
    std::unordered_map<rs_id, Move> moves;  // only what moved
    for (const auto &p : view.poses) {
      const auto old = then.find(p.id);
      if (old == then.end() || !std::memcmp(&old->second, &p.pose, sizeof p.pose)) continue;
      moves[p.id] = {RotationOf(p.pose.q), RotationOf(old->second.q), {p.pose.p[0], p.pose.p[1], p.pose.p[2]}, {old->second.p[0], old->second.p[1], old->second.p[2]}};
    }
    const Vec3 origin{pose.p[0], pose.p[1], pose.p[2]};
    const auto rotation = RotationOf(pose.q), rotation_then = RotationOf(eye.q);
    std::vector<float> out(size_t{3} * width * height);
    Look(view, pose, [&](size_t i, rs_id hit, double depth) {
      const double x = static_cast<double>(i % width) + 0.5, y = static_cast<double>(i / width) + 0.5;
      const bool found = hit && std::isfinite(depth);
      const double far = found ? depth : 1;
      Vec3 at = Rotate(rotation, {far, (width / 2.0 - x) / focal * far, (height / 2.0 - y) / focal * far});  // from the eye, or only a direction
      if (found) {
        for (int k = 0; k < 3; ++k) at[k] += origin[k];
        if (const auto m = moves.find(hit); m != moves.end()) {
          Vec3 on;
          for (int k = 0; k < 3; ++k) on[k] = at[k] - m->second.from[k];
          at = Rotate(m->second.old, back(m->second.now, on));
          for (int k = 0; k < 3; ++k) at[k] += m->second.to[k];
        }
        for (int k = 0; k < 3; ++k) at[k] -= eye.p[k];
      }
      const Vec3 seen = back(rotation_then, at);
      float *pixel = &out[3 * i];
      if (seen[0] > 1e-6) {
        pixel[0] = static_cast<float>(x - (width / 2.0 - focal * seen[1] / seen[0]));
        pixel[1] = static_cast<float>(y - (height / 2.0 - focal * seen[2] / seen[0]));
      } else pixel[0] = pixel[1] = std::numeric_limits<float>::quiet_NaN();  // it was behind the camera
      pixel[2] = found ? static_cast<float>(depth) : std::numeric_limits<float>::infinity();
    });
    if (flow.HasConnections()) PublishImage(flow, std::string(reinterpret_cast<const char *>(out.data()), out.size() * sizeof(float)), gz::msgs::PixelFormatType::RGB_FLOAT32, view.time);

    const bool filmed = video && video->Wanted();
    if (!filmed && !colored.HasConnections()) return;
    std::vector<float> speeds;
    for (size_t i = 0; i < out.size(); i += 3 * std::max<size_t>(out.size() / 60000, 1))
      if (std::isfinite(out[i])) speeds.push_back(std::hypot(out[i], out[i + 1]));
    if (!speeds.empty()) {
      const auto high = speeds.begin() + static_cast<std::ptrdiff_t>(speeds.size() * 98 / 100);
      std::nth_element(speeds.begin(), high, speeds.end());
      full += (std::max<double>(*high, 0.5) - full) * (full > 0 ? 0.1 : 1);
    }
    std::string data(out.size(), '\0');
    for (size_t i = 0; i < out.size(); i += 3) {
      const auto c = std::isfinite(out[i]) ? Wheel(out[i] / full, out[i + 1] / full) : std::array<uint8_t, 3>{0, 0, 0};
      std::memcpy(&data[i], c.data(), 3);
    }
    if (filmed) video->Frame(view.time, reinterpret_cast<const uint8_t *>(data.data()));
    if (colored.HasConnections()) PublishImage(colored, data, gz::msgs::PixelFormatType::RGB_INT8, view.time);
  }
};

}  // namespace

std::shared_ptr<RaySensor> MakeMotionCamera(const RaySensorSpec &spec) { return std::make_shared<MotionCamera>(spec); }

}  // namespace robosim

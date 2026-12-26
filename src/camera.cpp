#include "camera.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <sstream>
#include <stdexcept>

#include <gz/msgs/boolean.pb.h>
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

WideLens::WideLens(const sdf::Camera &c) {
  const uint32_t width = c.ImageWidth(), height = c.ImageHeight();
  if (!width || !height || width > 16384 || height > 16384) throw std::runtime_error("the image has no valid size");
  // r = c1 f fun(t / c2 + c3), where r = 1 lies at the left and right end of the image.
  double c1 = 1, c2 = 1, c3 = 0, f = 1;
  std::string function = "tan";
  const std::string type = c.LensType();
  if (type == "stereographic") c1 = 2, c2 = 2;
  else if (type == "equidistant") function = "id";
  else if (type == "equisolid_angle") c1 = 2, c2 = 2, function = "sin";
  else if (type == "orthographic") function = "sin";
  else if (type == "custom") c1 = c.LensC1(), c2 = c.LensC2(), c3 = c.LensC3(), f = c.LensFocalLength(), function = c.LensFunction();
  else if (type != "gnomonical" && !type.empty()) throw std::runtime_error("unknown type of lens: " + type);
  const auto fun = [&](double x) { return function == "tan" ? std::tan(x) : function == "sin" ? std::sin(x) : x; };
  if (c.LensScaleToHfov()) f = 1 / (c1 * fun(c.HorizontalFov().Radian() / 2 / c2 + c3));
  if (!(c1 * f * c2 > 0) || !std::isfinite(c1 * f)) throw std::runtime_error("the lens has no valid numbers");
  const double most = std::clamp(c.LensCutoffAngle().Radian(), 0.01, M_PI);
  const auto angle = [&](double radius) {  // NaN where this lens has no image
    const double x = radius / (c1 * f);
    return (( function == "tan" ? std::atan(x) : function == "sin" ? std::asin(x) : x) - c3) * c2;
  };

  // As sharp as the image in its middle, at least as the world asks.
  const double middle = width / 2.0 / std::max((angle(0.01) - angle(0)) / 0.01, 1e-3);  // pixels per radian
  side_width = static_cast<uint32_t>(std::clamp(std::max(2 * middle, static_cast<double>(c.LensEnvironmentTextureSize())), 128.0, 2048.0));
  const double focal_side = side_width / 2.0 - 1.5;  // a little more than 90 degrees, to mix across the edges
  side_fov = 2 * std::atan(side_width / 2.0 / focal_side);
  // Forwards, left, right, up, down, back: turned about z, or about y.
  const double h = std::sqrt(0.5);
  const std::array<double, 4> turns[6] = {{1, 0, 0, 0}, {h, 0, 0, h}, {h, 0, 0, -h}, {h, 0, -h, 0}, {h, 0, h, 0}, {0, 0, 0, 1}};
  int place[6] = {-1, -1, -1, -1, -1, -1};
  rays.resize(size_t{width} * height, {0, 0, -1});
  for (size_t i = 0; i < rays.size(); ++i) {
    const double x = (static_cast<double>(i % width) + 0.5 - width / 2.0) / (width / 2.0), y = (static_cast<double>(i / width) + 0.5 - height / 2.0) / (width / 2.0);
    const double radius = std::hypot(x, y), t = angle(radius);
    if (!(t >= 0 && t <= most)) continue;
    const double d[3] = {std::cos(t), radius > 0 ? -std::sin(t) * x / radius : 0, radius > 0 ? -std::sin(t) * y / radius : 0};  // forwards, left, up
    // Along each side's own axes: forwards, right, down.
    const double seen[6][3] = {{d[0], -d[1], -d[2]}, {d[1], d[0], -d[2]}, {-d[1], -d[0], -d[2]}, {d[2], -d[1], d[0]}, {-d[2], -d[1], -d[0]}, {-d[0], d[1], -d[2]}};
    int best = 0;
    for (int k = 1; k < 6; ++k)
      if (seen[k][0] > seen[best][0] + 1e-9) best = k;
    if (place[best] < 0) place[best] = static_cast<int>(sides.size()), sides.push_back(turns[best]);
    const double *s = seen[best];
    rays[i] = {static_cast<float>(side_width / 2.0 + focal_side * s[1] / s[0] - 0.5), static_cast<float>(side_width / 2.0 + focal_side * s[2] / s[0] - 0.5),
               static_cast<int8_t>(place[best])};
  }
  if (sides.empty()) throw std::runtime_error("the lens sees nothing");

  // The polynomial of OpenCV's and ROS's fisheye model that comes nearest to this lens.
  double reach = most, a[4][5] = {};
  while (reach > 0.05 && !(c1 * f * fun(reach / c2 + c3) <= std::hypot(1.0, static_cast<double>(height) / width) && fun((reach - 0.01) / c2 + c3) < fun(reach / c2 + c3)))
    reach -= 0.01;
  focal = middle;
  for (int i = 1; i <= 200; ++i) {
    const double t = reach * i / 200, miss = width / 2.0 * c1 * f * fun(t / c2 + c3) / focal - t;
    double p[4];
    for (int n = 0; n < 4; ++n) p[n] = std::pow(t, 3 + 2 * n);
    for (int n = 0; n < 4; ++n) {
      for (int m = 0; m < 4; ++m) a[n][m] += p[n] * p[m];
      a[n][4] += p[n] * miss;
    }
  }
  for (int n = 0; n < 4; ++n) {
    int pivot = n;
    for (int m = n + 1; m < 4; ++m)
      if (std::fabs(a[m][n]) > std::fabs(a[pivot][n])) pivot = m;
    std::swap(a[n], a[pivot]);
    for (int m = 0; m < 4; ++m) {
      if (m == n || a[n][n] == 0) continue;
      const double times = a[m][n] / a[n][n];
      for (int o = n; o < 5; ++o) a[m][o] -= times * a[n][o];
    }
  }
  for (int n = 0; n < 4; ++n) k[n] = a[n][n] != 0 ? a[n][4] / a[n][n] : 0;
}

std::string ShortName(const std::string &scope) {
  // "world/W/model/M/link/L/sensor/S"
  const size_t at = scope.find("model/"), from = at == std::string::npos ? 0 : at + 6;
  return scope.substr(from, scope.find('/', from) - from) + '/' + scope.substr(scope.rfind('/') + 1);
}

void StreamAsAsked(const sdf::Camera &camera, VideoHub &video, const std::string &name) {
  const auto root = camera.Element();
  if (!root || !root->HasElement("robosim:stream")) return;
  for (auto e = root->GetElement("robosim:stream"); e; e = e->GetNextElement("robosim:stream")) {
    std::string words = "camera=" + name;
    for (size_t i = 0; i < e->GetAttributeCount(); ++i) words += ' ' + e->GetAttribute(static_cast<unsigned>(i))->GetKey() + "=\"" + e->GetAttribute(static_cast<unsigned>(i))->GetAsString() + '"';
    video.Tell(words);
  }
}

// What the perfect camera of a wide lens would be; only its size is used.
static sdf::Camera Flat(const sdf::Camera &c, bool wide) {
  if (!wide) return c;
  sdf::Camera flat;
  flat.SetImageWidth(c.ImageWidth()), flat.SetImageHeight(c.ImageHeight());
  return flat;
}

CameraTopics::CameraTopics(const rs_camera &c, const sdf::Sensor &sensor, const std::string &scope, const std::string &tf_name, VideoHub *video)
    : camera(c), settings_(*sensor.CameraSensor()), usual_fov_(settings_.HorizontalFov().Radian()), glass_(static_cast<uint32_t>(c.id) + 1), lens_(Flat(*sensor.CameraSensor(), sensor.Type() == sdf::SensorType::WIDE_ANGLE_CAMERA)), random_(static_cast<uint32_t>(c.id) + 1) {
  const sdf::Camera &settings = *sensor.CameraSensor();
  camera.width = lens_.drawn_width, camera.height = lens_.drawn_height, camera.horizontal_fov = lens_.drawn_fov;
  if (sensor.Type() == sdf::SensorType::WIDE_ANGLE_CAMERA) {
    wide_ = std::make_unique<WideLens>(settings);
    camera.width = camera.height = wide_->side_width, camera.horizontal_fov = wide_->side_fov;
    camera.side_count = static_cast<uint32_t>(wide_->sides.size());
    for (size_t i = 0; i < wide_->sides.size(); ++i) std::copy(wide_->sides[i].begin(), wide_->sides[i].end(), camera.sides[i]);
  }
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
  if (settings.Triggered()) {
    triggered_ = true;
    std::string pull = gz::transport::TopicUtils::AsValidTopic(settings.TriggerTopic().empty() ? first + "/trigger" : settings.TriggerTopic());
    if (pull.empty()) throw std::runtime_error("not a valid trigger topic: " + settings.TriggerTopic());
    node_.Subscribe<gz::msgs::Boolean>(pull, [this](const gz::msgs::Boolean &m) { if (m.data()) pulled_ = true; });
  }
  frame_ = settings.OpticalFrameId();
  if (frame_.empty()) frame_ = SensorFrame(sensor, tf_name);

  switch (settings.PixelFormat()) {
    case sdf::PixelFormatType::L_INT8: format_ = gz::msgs::PixelFormatType::L_INT8; break;
    case sdf::PixelFormatType::L_INT16: format_ = gz::msgs::PixelFormatType::L_INT16; break;
    case sdf::PixelFormatType::BGR_INT8: format_ = gz::msgs::PixelFormatType::BGR_INT8; break;
    default: format_ = gz::msgs::PixelFormatType::RGB_INT8;
  }
  if (c.color) {
    // Rain hits the glass of every camera, unless the model says that it has none that could get wet.
    const auto e = settings.Element();
    PutGlass(e && e->HasElement("robosim:glass") ? e->Get<double>("robosim:glass") : 12);
  }
  name_ = PlainName(ShortName(scope));
  if (const auto root = settings.Element(); root && root->HasElement("robosim:optics")) {
    std::vector<Word> words;
    const auto e = root->GetElement("robosim:optics");
    for (size_t i = 0; i < e->GetAttributeCount(); ++i) words.push_back({e->GetAttribute(static_cast<unsigned>(i))->GetKey(), e->GetAttribute(static_cast<unsigned>(i))->GetAsString()});
    Tell(words);
  }
  own_ = settings_, own_optics_ = glass_.Settings(), own_glass_mm_ = glass_mm_;
  ShowHost();
  if (c.color && video) {
    video_ = video->Tap(name_, lens_.width, lens_.height, sensor.UpdateRate(), c.id);
    name_ = video_->name;
    StreamAsAsked(settings, *video, name_);
  }
  if (const sdf::Noise &noise = settings.ImageNoise(); noise.Type() != sdf::NoiseType::NONE)
    noise_mean_ = noise.Mean(), noise_deviation_ = noise.StdDev();
  if (noise_deviation_ > 0) {
    std::normal_distribution<float> normal;
    normal_.resize(1 << 16);
    for (float &v : normal_) v = normal(random_);
  }
}

void CameraTopics::PutGlass(double mm) {
  if (mm != 0 && !(mm >= 2 && mm <= 500)) throw std::runtime_error("the glass before the lens is 2 to 500 mm wide where the picture goes through, or 0 for a dry one");
  glass_mm_ = mm, gets_wet_ = mm > 0;
  drops_ = std::make_unique<LensDrops>(mm > 0 ? mm : 12, static_cast<uint32_t>(camera.id) + 1);
}

void CameraTopics::Wet(const Wetting &now) {
  std::lock_guard lock(mutex_);
  wetting_ = now;
}

void CameraTopics::Turn(const Turning &now) {
  std::lock_guard lock(mutex_);
  turning_ = now;
}

rs_camera CameraTopics::Camera() const {
  std::lock_guard lock(mutex_);
  return camera;
}

void CameraTopics::ShowHost() {
  const Optics &o = glass_.Settings();
  camera.manual_exposure = o.manual;
  // By the usual formula for reflected light; a host's stops count from a sunny day, which is 15 there.
  camera.stops = o.manual ? 3 - std::log2(o.f_number * o.f_number / o.shutter * 100 / o.iso) + o.ev : o.ev;
  camera.f_number = o.f_number, camera.focus = o.focus, camera.sensor_width = o.sensor, camera.shutter = o.shutter;
  camera.bloom = o.bloom, camera.flare = o.flare;
  rolls_ = o.rolling > 0;
}

std::string CameraTopics::Tell(const std::vector<Word> &words) {
  std::lock_guard lock(mutex_);
  Optics optics = glass_.Settings();
  sdf::Camera next = settings_;
  double glass = glass_mm_;
  bool bent = false;
  for (const Word &w : words)
    if (w.key == "reset") optics = own_optics_, next = own_, glass = own_glass_mm_, bent = !wide_;
  const auto open = [&](double radian) {
    if (wide_) throw std::runtime_error("the angle of a wide angle lens stays as its model says");
    if (!(radian > 0.0017 && radian < 3.05)) throw std::runtime_error("fov goes from 0.1 to 174 degrees");
    // The numbers of a measured lens grow with its focal length.
    if (next.HasLensIntrinsics() && next.LensIntrinsicsFx() > 0) {
      const double times = std::tan(next.HorizontalFov().Radian() / 2) / std::tan(radian / 2);
      next.SetLensIntrinsicsFx(next.LensIntrinsicsFx() * times), next.SetLensIntrinsicsFy(next.LensIntrinsicsFy() * times);
    }
    next.SetHorizontalFov(radian), bent = true;
  };
  for (const Word &w : words) {
    if (w.key == "reset" || optics.Set(w.key, w.text)) continue;
    if (w.key == "glass" && camera.color) glass = w.Number(0, 500);
    else if (w.key == "fov") open(w.Number() * M_PI / 180);
    else if (w.key == "zoom") open(2 * std::atan(std::tan(usual_fov_ / 2) / w.Number(0.05, 1000)));
    else if (w.key == "focal") open(2 * std::atan(optics.sensor / 2 / w.Number(0.1, 5000)));
    else if (w.key == "k1") next.SetDistortionK1(w.Number(-5, 5)), bent = true;
    else if (w.key == "k2") next.SetDistortionK2(w.Number(-5, 5)), bent = true;
    else if (w.key == "k3") next.SetDistortionK3(w.Number(-5, 5)), bent = true;
    else if (w.key == "p1") next.SetDistortionP1(w.Number(-1, 1)), bent = true;
    else if (w.key == "p2") next.SetDistortionP2(w.Number(-1, 1)), bent = true;
    else throw std::runtime_error("a camera has no setting " + w.key);
  }
  if (glass != glass_mm_) PutGlass(glass);  // may throw
  if (bent && wide_) throw std::runtime_error("the lens of a wide angle camera stays as its model says");
  if (bent) {
    Lens lens(next);  // may throw
    before_ = {camera.width, camera.height};
    lens_ = std::move(lens), settings_ = next, look_ = nullptr;
    camera.width = lens_.drawn_width, camera.height = lens_.drawn_height, camera.horizontal_fov = lens_.drawn_fov;
  }
  if (!words.empty()) glass_.Set(optics), ShowHost(), ++camera.version;

  std::ostringstream out;
  const double fov = 2 * std::atan(lens_.width / (2 * lens_.fx));
  out << "camera=" << Quoted(Name()) << " size=" << lens_.width << 'x' << lens_.height << " rate=" << camera.update_rate << " topic=" << Quoted(camera.topic) << " fov=" << (wide_ ? usual_fov_ : fov) * 180 / M_PI;
  if (wide_) out << " lens=wide";
  else out << " focal=" << optics.sensor / 2 / std::tan(fov / 2) << " k1=" << lens_.distortion[0] << " k2=" << lens_.distortion[1] << " p1=" << lens_.distortion[2] << " p2=" << lens_.distortion[3] << " k3=" << lens_.distortion[4];
  if (camera.color) out << " glass=" << glass_mm_;
  out << ' ' << optics.Tell();
  return out.str();
}

bool CameraTopics::Wanted() const {
  if (triggered_ && !pulled_) return false;
  const bool heard = (camera.color && color_.HasConnections()) || (camera.depth && (depth_.HasConnections() || points_.HasConnections())) ||
         info_.HasConnections() || (video_ && video_->Wanted());
  return heard && (!triggered_ || pulled_.exchange(false));
}

void CameraTopics::PublishSide(uint32_t side, int64_t time, const void *rgb, size_t size, std::vector<uint8_t> *taken) {
  if (!wide_ || side >= wide_->sides.size()) throw std::runtime_error("the camera has no such side");
  const size_t width = wide_->side_width;
  if (size != 3 * width * width) throw std::runtime_error("the image has the wrong size");
  std::lock_guard lock(mutex_);
  auto &round = rounds_[time];
  round.resize(wide_->sides.size());
  const auto *in = static_cast<const uint8_t *>(rgb);
  round[side].assign(in, in + size);
  if (std::any_of(round.begin(), round.end(), [](const auto &s) { return s.empty(); })) {
    while (rounds_.size() > 8) rounds_.erase(rounds_.begin());  // some image never came
    return;
  }
  std::vector<uint8_t> color(3 * wide_->rays.size());
  for (size_t i = 0; i < wide_->rays.size(); ++i) {
    const auto &r = wide_->rays[i];
    if (r.side < 0) continue;
    const float u = std::clamp(r.u, 0.0f, static_cast<float>(width - 1)), v = std::clamp(r.v, 0.0f, static_cast<float>(width - 1));
    const size_t x = std::min(static_cast<size_t>(u), width - 2), y = std::min(static_cast<size_t>(v), width - 2);
    const float a = u - static_cast<float>(x), b = v - static_cast<float>(y);
    const uint8_t *p = &round[r.side][3 * (y * width + x)], *q = p + 3 * width;
    for (int k = 0; k < 3; ++k)
      color[3 * i + k] = static_cast<uint8_t>((p[k] * (1 - a) + p[k + 3] * a) * (1 - b) + (q[k] * (1 - a) + q[k + 3] * a) * b + 0.5f);
  }
  rounds_.erase(rounds_.begin(), ++rounds_.find(time));  // older ones will not be completed
  Finish(true, time, std::move(color), {}, taken);
}

std::shared_ptr<const CameraLook> CameraTopics::Look() {
  std::lock_guard lock(mutex_);
  if (look_) return look_;
  auto look = std::make_shared<CameraLook>();
  look->width = lens_.width, look->height = lens_.height, look->near = camera.near_clip, look->far = camera.far_clip;
  look->fx = lens_.fx, look->fy = lens_.fy, look->cx = lens_.cx, look->cy = lens_.cy;
  look->distortion.assign(lens_.distortion, lens_.distortion + 5);
  look->rays.resize(size_t{lens_.width} * lens_.height);
  const auto unit = [](double x, double y, double z) {
    const double l = std::sqrt(x * x + y * y + z * z);
    return std::array<float, 3>{static_cast<float>(x / l), static_cast<float>(y / l), static_cast<float>(z / l)};
  };
  if (wide_) {
    look->wide = true;
    look->fx = look->fy = wide_->focal, look->cx = lens_.width / 2.0, look->cy = lens_.height / 2.0;
    look->distortion.assign(wide_->k, wide_->k + 4);
    const double middle = wide_->side_width / 2.0 - 0.5, focal = wide_->side_width / (2 * std::tan(wide_->side_fov / 2));
    for (size_t i = 0; i < look->rays.size(); ++i) {
      const auto &r = wide_->rays[i];
      if (r.side < 0) continue;
      const auto &q = wide_->sides[r.side];
      const auto v = gz::math::Quaterniond(q[0], q[1], q[2], q[3]).RotateVector({1, (middle - r.u) / focal, (middle - r.v) / focal});
      look->rays[i] = unit(v.X(), v.Y(), v.Z());
    }
  } else {
    for (size_t i = 0; i < look->rays.size(); ++i)
      if (const auto &r = lens_.Rays()[i]; lens_.Perfect() || r.u >= 0) look->rays[i] = unit(1, -r.x, -r.y);
  }
  return look_ = std::move(look);
}

gz::msgs::CameraInfo CameraTopics::Info(int64_t time) const {
  if (!wide_) return PinholeInfo(frame_, time, lens_.width, lens_.height, lens_.fx, lens_.fy, lens_.cx, lens_.cy, lens_.distortion);
  auto m = PinholeInfo(frame_, time, lens_.width, lens_.height, wide_->focal, wide_->focal, lens_.width / 2.0, lens_.height / 2.0, nullptr);
  m.mutable_distortion()->set_model(gz::msgs::CameraInfo::Distortion::EQUIDISTANT);
  m.mutable_distortion()->clear_k();
  for (const double v : wide_->k) m.mutable_distortion()->add_k(v);
  return m;
}

float CameraTopics::Noise() {
  const float normal = normal_.empty() ? 0 : normal_[random_() >> 7 & 0xffff];
  return static_cast<float>(noise_mean_ + noise_deviation_ * normal);
}

void CameraTopics::Publish(rs_image_format format, int64_t time, const void *pixels, size_t size, std::vector<uint8_t> *taken,
                           const Haze *haze) {
  const bool is_color = format == RS_IMAGE_RGB8;
  if (!is_color && format != RS_IMAGE_DEPTH32F) throw std::runtime_error("unknown image format");
  if (wide_) throw std::runtime_error("this camera wants its sides");
  if (!(is_color ? camera.color : camera.depth)) throw std::runtime_error("the camera does not make this kind of image");
  const auto look = haze && !is_color ? Look() : nullptr;
  std::lock_guard lock(mutex_);
  const uint32_t from_width = camera.width, from_height = camera.height;
  if (size != size_t{from_width} * (is_color ? 3 : 4) * from_height) {
    if (size == size_t{before_.first} * (is_color ? 3 : 4) * before_.second) return;  // drawn before the lens changed
    throw std::runtime_error("the image has the wrong size");
  }
  const size_t count = size_t{lens_.width} * lens_.height;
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
    }
    if (look) Blur(*haze, time, *look, depth);
  }
  Finish(is_color, time, std::move(color), std::move(depth), taken);
}

// Smoke, fog, drops and flakes do to depth what they do to the ranges of a LiDAR.
void CameraTopics::Blur(const Haze &haze, int64_t time, const CameraLook &look, std::vector<float> &depth) const {
  static const Marks none;
  static const std::vector<rs_entity_pose> still;
  static const Motions slow;
  const RayView view{*haze.scene, none, still, time, slow, haze.air, haze.smoke.get()};
  const Vec3 origin{haze.pose.p[0], haze.pose.p[1], haze.pose.p[2]};
  const auto rotation = RotationOf(haze.pose.q);
  const uint64_t seed = static_cast<uint64_t>(time) * 0x2545f4914f6cdd1du ^ camera.id;
  InParts(depth.size(), [&](size_t from, size_t to) {
    for (size_t i = from; i < to; ++i) {
      const auto &r = look.rays[i];
      if (r[0] <= 0) continue;
      const Vec3 dir = Rotate(rotation, {r[0], r[1], r[2]});
      const double near = camera.depth_near / r[0], far = camera.depth_far / r[0], before = std::isfinite(depth[i]) ? depth[i] / r[0] : INFINITY;
      double range = before;
      if (haze.smoke) {
        const double back = haze.smoke->Cast(origin, dir, near, std::min(range, far), seed ^ (static_cast<uint64_t>(i) << 32));
        if (back < std::min(range, far)) range = back;
      }
      if (haze.air.rain > 0 || haze.air.snow > 0) {
        const double back = view.Drop(origin, dir, std::min(range, far), far, ~seed ^ (static_cast<uint64_t>(i) << 32));
        if (back >= near && std::isfinite(back)) range = back;
      }
      range = view.Echo(range, far);
      if (range != before) depth[i] = static_cast<float>(range * r[0]);
    }
  });
}

// Noise and all that is sent, with mutex_ held. `taken` gets the finished colours.
void CameraTopics::Finish(bool is_color, int64_t time, std::vector<uint8_t> &&color, std::vector<float> &&depth, std::vector<uint8_t> *taken) {
  const size_t count = size_t{lens_.width} * lens_.height;
  if (drops_ && is_color) {
    // Light meets the glass first, then the lens and the sensor. A lens that says nothing of its opening has f/2.8.
    const Optics &o = glass_.Settings();
    const double tangent = wide_ ? 1.2 : lens_.width / (2 * lens_.fx);
    drops_->Look(tangent, o.sensor / 2 / tangent / (o.f_number > 0 ? o.f_number : 2.8));
    drops_->Cover(o.ice);
    if (gets_wet_) drops_->Step(time, wetting_);
    drops_->Paint(color.data(), lens_.width, lens_.height);
  }
  if (is_color) glass_.Work(color, lens_.width, lens_.height, {lens_.fx, lens_.fy, lens_.cx, lens_.cy}, turning_);
  const bool noisy = (noise_deviation_ > 0 || noise_mean_ != 0) && is_color == (camera.color != 0);
  if (noisy && !is_color)
    for (float &d : depth)
      if (std::isfinite(d)) d = std::clamp(d + Noise(), static_cast<float>(camera.depth_near), static_cast<float>(camera.depth_far));
  if (noisy && is_color) {
    // A grey sensor has one noise per pixel, a colour sensor one per colour.
    const size_t same = format_ == gz::msgs::PixelFormatType::L_INT8 || format_ == gz::msgs::PixelFormatType::L_INT16 ? 3 : 1;
    float noise = 0;
    for (size_t i = 0; i < color.size(); ++i) {
      if (i % same == 0) noise = 255 * Noise() + 0.5f;
      color[i] = static_cast<uint8_t>(std::clamp(static_cast<float>(color[i]) + noise, 0.0f, 255.0f));
    }
  }

  if (taken && is_color) *taken = color;
  if (is_color && video_ && video_->Wanted()) video_->Frame(time, color.data());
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
    info_.Publish(Info(time));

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

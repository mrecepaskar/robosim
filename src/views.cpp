#include "views.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <mutex>
#include <stdexcept>

#include <gz/math/Pose3.hh>
#include <gz/msgs/Factory.hh>
#include <gz/msgs/convert/Pose.hh>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/pointcloud_packed.pb.h>
#include <gz/transport/Node.hh>

namespace robosim {
namespace {

using Clock = std::chrono::steady_clock;
constexpr size_t kMostText = 6000;

// One node for all questions about topics: a new one would first have to discover the others.
gz::transport::Node &Asker() {
  static gz::transport::Node node;
  return node;
}

template <typename T, typename... A>
std::string Format(const char *format, T first, A... rest) {
  char out[256];
  std::snprintf(out, sizeof out, format, first, rest...);
  return out;
}

struct Content {
  int32_t kind = RS_VIEW_NOTHING;
  std::string text;
  uint32_t width = 0, height = 0;
  std::vector<uint8_t> rgba;
  std::vector<float> points;
};

template <typename T>
std::string Grey(const std::string &data, size_t count, float unit, std::vector<uint8_t> &out) {
  std::vector<T> values(count);
  std::memcpy(values.data(), data.data(), count * sizeof(T));
  float low = INFINITY, high = -INFINITY;
  for (const T v : values)
    if (const float f = static_cast<float>(v); std::isfinite(f)) low = std::min(low, f), high = std::max(high, f);
  const float scale = high > low ? 255 / (high - low) : 0;
  for (size_t i = 0; i < count; ++i) {
    const float f = static_cast<float>(values[i]);
    const uint8_t g = std::isfinite(f) ? static_cast<uint8_t>((f - low) * scale) : f > 0 ? 255 : 0;
    out[4 * i] = out[4 * i + 1] = out[4 * i + 2] = g;
  }
  return high >= low ? Format("   black %.2f   white %.2f", low * unit, high * unit) : "   nothing in range";
}

Content FromImage(const gz::msgs::Image &m) {
  Content c;
  const size_t count = size_t(m.width()) * m.height(), size = m.data().size();
  const auto *from = reinterpret_cast<const uint8_t *>(m.data().data());
  const std::string name = gz::msgs::PixelFormatType_Name(m.pixel_format_type());
  c.text = std::to_string(m.width()) + " x " + std::to_string(m.height()) + "   " + name;
  c.kind = RS_VIEW_TEXT;
  if (!count || count > (size_t(1) << 26)) return c;
  c.rgba.assign(4 * count, 255);
  const auto bytes = [&](int channels, int r, int g, int b) {
    if (size < count * channels) return false;
    for (size_t i = 0; i < count; ++i, from += channels) c.rgba[4 * i] = from[r], c.rgba[4 * i + 1] = from[g], c.rgba[4 * i + 2] = from[b];
    return true;
  };
  bool ok = false;
  switch (m.pixel_format_type()) {
    case gz::msgs::RGB_INT8: ok = bytes(3, 0, 1, 2); break;
    case gz::msgs::BGR_INT8: ok = bytes(3, 2, 1, 0); break;
    case gz::msgs::RGBA_INT8: ok = bytes(4, 0, 1, 2); break;
    case gz::msgs::BGRA_INT8: ok = bytes(4, 2, 1, 0); break;
    case gz::msgs::L_INT8: ok = bytes(1, 0, 0, 0); break;
    case gz::msgs::L_INT16:
      if ((ok = size >= 2 * count)) c.text += Grey<uint16_t>(m.data(), count, 1, c.rgba);
      break;
    case gz::msgs::R_FLOAT32:
      if ((ok = size >= 4 * count)) c.text += Grey<float>(m.data(), count, 1, c.rgba);
      break;
    default: break;
  }
  if (ok) c.kind = RS_VIEW_IMAGE, c.width = m.width(), c.height = m.height();
  else c.text += "   cannot be shown";
  return c;
}

Content FromScan(const gz::msgs::LaserScan &m) {
  Content c;
  c.kind = RS_VIEW_POINTS;
  gz::math::Pose3d at = gz::msgs::Convert(m.world_pose());
  for (const auto &field : m.header().data())
    if (double p[7]; field.key() == "robosim_pose" && field.value_size() &&
        std::sscanf(field.value(0).c_str(), "%lf %lf %lf %lf %lf %lf %lf", p, p + 1, p + 2, p + 3, p + 4, p + 5, p + 6) == 7)
      at = {p[0], p[1], p[2], p[3], p[4], p[5], p[6]};
  const size_t columns = m.count(), rows = std::max(1u, m.vertical_count());
  double nearest = INFINITY;
  for (size_t j = 0; j < rows; ++j) {
    const double up = m.vertical_angle_min() + j * m.vertical_angle_step();
    for (size_t i = 0; i < columns && j * columns + i < size_t(m.ranges_size()); ++i) {
      const double range = m.ranges(static_cast<int>(j * columns + i)), side = m.angle_min() + i * m.angle_step();
      if (!std::isfinite(range) || range < m.range_min() || range > m.range_max()) continue;
      nearest = std::min(nearest, range);
      const auto p = at.CoordPositionAdd({range * std::cos(up) * std::cos(side), range * std::cos(up) * std::sin(side), range * std::sin(up)});
      c.points.insert(c.points.end(), {static_cast<float>(p.X()), static_cast<float>(p.Y()), static_cast<float>(p.Z())});
    }
  }
  c.text = Format("%zu x %zu rays   %zu hits", columns, rows, c.points.size() / 3);
  if (std::isfinite(nearest)) c.text += Format("   nearest %.2f m", nearest);
  return c;
}

Content From(const char *data, size_t size, const std::string &type) {
  Content c;
  c.kind = RS_VIEW_TEXT;
  if (type == "gz.msgs.Image") {
    gz::msgs::Image m;
    if (m.ParseFromArray(data, static_cast<int>(size))) return FromImage(m);
  } else if (type == "gz.msgs.LaserScan") {
    gz::msgs::LaserScan m;
    if (m.ParseFromArray(data, static_cast<int>(size))) return FromScan(m);
  } else if (type == "gz.msgs.PointCloudPacked") {
    gz::msgs::PointCloudPacked m;
    if (m.ParseFromArray(data, static_cast<int>(size))) {
      c.text = Format("%u x %u points, ", m.width(), m.height()) + std::to_string(m.point_step()) + " bytes each";
      return c;
    }
  } else if (const auto m = gz::msgs::Factory::New(type); m && m->ParseFromArray(data, static_cast<int>(size))) {
    c.text = m->DebugString();
    if (c.text.size() > kMostText) c.text.resize(kMostText), c.text += "\n...";
    return c;
  }
  c.text = std::to_string(size) + " bytes of a type that is not known here";
  return c;
}

std::vector<rs_topic> TopicsNow() {
  std::vector<std::string> names;
  Asker().TopicList(names);
  std::sort(names.begin(), names.end());
  std::vector<rs_topic> topics;
  for (const auto &name : names) {
    std::vector<gz::transport::MessagePublisher> publishers, subscribers;
    if (!Asker().TopicInfo(name, publishers, subscribers) || publishers.empty()) continue;
    rs_topic t{};
    std::snprintf(t.name, sizeof t.name, "%s", name.c_str());
    std::snprintf(t.type, sizeof t.type, "%s", publishers.front().MsgTypeName().c_str());
    topics.push_back(t);
  }
  return topics;
}

// Shared with the callback, which may still run while the view ends.
struct State {
  std::mutex mutex;
  Content newest, shown;
  std::string type, shown_type;
  std::deque<Clock::time_point> times;
  uint64_t messages = 0;
  bool wanted = true, fresh = false;
  rs_view_data data{};
};
}  // namespace

struct View::Impl {
  std::shared_ptr<State> state = std::make_shared<State>();
  gz::transport::Node node;
};

std::vector<rs_topic> Topics() { return TopicsNow(); }

View::View(const std::string &topic) : impl_(std::make_unique<Impl>()) {
  const auto heard = [v = impl_->state](const char *data, size_t size, const gz::transport::MessageInfo &info) {
    const auto now = Clock::now();
    {
      std::lock_guard lock(v->mutex);
      ++v->messages;
      v->times.push_back(now);
      while (v->times.size() > 2 && now - v->times.front() > std::chrono::seconds(2)) v->times.pop_front();
      // Converting costs time, so there is only ever one message ahead of the reader.
      if (!v->wanted) return;
      v->wanted = false;
    }
    Content c = From(data, size, info.Type());
    std::lock_guard lock(v->mutex);
    v->newest = std::move(c), v->type = info.Type(), v->fresh = true;
  };
  if (!impl_->node.SubscribeRaw(topic, heard)) throw std::runtime_error("cannot listen to " + topic);
}

View::~View() = default;

const rs_view_data &View::Read() {
  State &v = *impl_->state;
  std::lock_guard lock(v.mutex);
  if (v.fresh) std::swap(v.shown, v.newest), v.shown_type = v.type, v.fresh = false, v.wanted = true;
  const auto now = Clock::now();
  while (!v.times.empty() && now - v.times.front() > std::chrono::seconds(4)) v.times.pop_front();
  const double seconds = v.times.size() < 2 ? 0 : std::chrono::duration<double>(v.times.back() - v.times.front()).count();
  rs_view_data &d = v.data;
  d.kind = v.shown.kind, d.messages = v.messages, d.rate = seconds > 0 ? (v.times.size() - 1) / seconds : 0;
  d.type = v.shown_type.c_str(), d.text = v.shown.text.c_str();
  d.width = v.shown.width, d.height = v.shown.height, d.rgba = v.shown.rgba.empty() ? nullptr : v.shown.rgba.data();
  d.point_count = v.shown.points.size() / 3, d.points = v.shown.points.empty() ? nullptr : v.shown.points.data();
  return d;
}

}  // namespace robosim

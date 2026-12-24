#include "markers.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <mutex>
#include <unordered_map>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/marker.pb.h>
#include <gz/msgs/marker_v.pb.h>
#include <gz/transport/Node.hh>

namespace robosim {
namespace {

using Message = gz::msgs::Marker;
using Vec = std::array<double, 3>;

struct Points {
  std::vector<float> at, colors;
  uint64_t stamp = 0;
  void Add(const Vec &p) {
    for (const double v : p) at.push_back(static_cast<float>(v));
  }
  void Triangle(const Vec &a, const Vec &b, const Vec &c) { Add(a), Add(b), Add(c); }
  void Quad(const Vec &a, const Vec &b, const Vec &c, const Vec &d) { Triangle(a, b, c), Triangle(a, c, d); }
};

constexpr int kRound = 24;

// A body around z, from pairs of radius and height, bottom first.
void Turn(Points &out, const std::vector<std::pair<double, double>> &outline) {
  const auto at = [](std::pair<double, double> p, int k) {
    const double a = 2 * M_PI * k / kRound;
    return Vec{p.first * std::cos(a), p.first * std::sin(a), p.second};
  };
  for (size_t i = 0; i + 1 < outline.size(); ++i)
    for (int k = 0; k < kRound; ++k) {
      const auto &lo = outline[i], &hi = outline[i + 1];
      if (lo.first > 0) out.Triangle(at(lo, k), at(lo, k + 1), at(hi, k + 1));
      if (hi.first > 0) out.Triangle(at(lo, k), at(hi, k + 1), at(hi, k));
    }
}

std::vector<std::pair<double, double>> Ball(double radius, double straight) {
  std::vector<std::pair<double, double>> out;
  for (int half = 0; half < 2; ++half)
    for (int i = 0; i <= kRound / 4; ++i) {
      const double a = M_PI / 2 * (static_cast<double>(i) / (kRound / 4) + half - 1);
      out.emplace_back(half && i == kRound / 4 ? 0 : !half && !i ? 0 : radius * std::cos(a), radius * std::sin(a) + (half ? straight : -straight) / 2);
    }
  return out;
}

const std::vector<std::pair<double, double>> &ArrowOutline() {
  static const std::vector<std::pair<double, double>> outline{{0, -0.5}, {0.1, -0.5}, {0.1, 0.2}, {0.25, 0.2}, {0, 0.5}};
  return outline;
}

// Shapes that fill a cube of one metre, as in gz-rendering; the scale does the rest.
std::shared_ptr<const Points> Shape(Message::Type type) {
  static std::mutex mutex;
  static std::map<int, std::shared_ptr<const Points>> known;
  std::lock_guard lock(mutex);
  auto &entry = known[type];
  if (entry) return entry;
  auto out = std::make_shared<Points>();
  constexpr double h = 0.5;
  switch (type) {
    case Message::BOX:
      for (int axis = 0; axis < 3; ++axis)
        for (const double side : {-h, h}) {
          Vec corner[4];
          const double turn[4][2] = {{-h, -h}, {h, -h}, {h, h}, {-h, h}};
          for (int c = 0; c < 4; ++c) {
            corner[c][axis] = side;
            corner[c][(axis + 1) % 3] = turn[side > 0 ? c : 3 - c][0];
            corner[c][(axis + 2) % 3] = turn[side > 0 ? c : 3 - c][1];
          }
          out->Quad(corner[0], corner[1], corner[2], corner[3]);
        }
      break;
    case Message::CYLINDER: Turn(*out, {{0, -h}, {h, -h}, {h, h}, {0, h}}); break;
    case Message::CONE: Turn(*out, {{0, -h}, {h, -h}, {0, h}}); break;
    case Message::CAPSULE: Turn(*out, Ball(h, 1)); break;
    case Message::ARROW: Turn(*out, ArrowOutline()); break;
    case Message::AXIS: {
      // Three arrows of one metre from the middle: red x, green y, blue z.
      Points up;
      Turn(up, ArrowOutline());
      for (int axis = 0; axis < 3; ++axis)
        for (size_t i = 0; i < up.at.size(); i += 3) {
          Vec p;
          p[axis] = up.at[i + 2] + 0.5;
          p[(axis + 1) % 3] = up.at[i] * 0.3, p[(axis + 2) % 3] = up.at[i + 1] * 0.3;
          out->Add(p);
          for (int c = 0; c < 4; ++c) out->colors.push_back(c == axis || c == 3 ? 1.f : 0.f);
        }
      break;
    }
    default: Turn(*out, Ball(h, 0));  // spheres and ellipsoids
  }
  out->stamp = static_cast<uint64_t>(type);
  return entry = out;
}

uint64_t Hash(const std::vector<float> &values, uint64_t h) {
  for (const float v : values) {
    uint32_t bits;
    std::memcpy(&bits, &v, sizeof bits);
    h = (h ^ bits) * 0x100000001b3ULL;
  }
  return h;
}

void ReadColor(const gz::msgs::Material &m, float out[4]) {
  const auto &c = m.has_diffuse() ? m.diffuse() : m.ambient();
  out[0] = c.r(), out[1] = c.g(), out[2] = c.b(), out[3] = c.a();
}

struct Mark {
  rs_marker view{};
  std::shared_ptr<const Points> points;
  std::shared_ptr<const std::string> text;
  std::string parent;
  int64_t lifetime = 0, until = 0;  // of the simulation; 0: for ever
};

bool Fill(const Message &m, Mark &mark) {
  rs_marker &v = mark.view;
  v.for_all = m.visibility() == Message::ALL;
  if (m.has_scale()) v.scale[0] = m.scale().x(), v.scale[1] = m.scale().y(), v.scale[2] = m.scale().z();
  if (m.has_pose()) {
    const auto &p = m.pose().position();
    const auto &q = m.pose().orientation();
    const double length = std::hypot(std::hypot(q.w(), q.x()), std::hypot(q.y(), q.z()));
    v.pose = {{p.x(), p.y(), p.z()}, {1, 0, 0, 0}};
    if (length > 0) v.pose.q[0] = q.w() / length, v.pose.q[1] = q.x() / length, v.pose.q[2] = q.y() / length, v.pose.q[3] = q.z() / length;
    for (const double x : v.pose.p)
      if (!std::isfinite(x)) return false;
  }
  if (m.has_material()) ReadColor(m.material(), v.color);
  if (!m.parent().empty()) mark.parent = m.parent();
  const Vec given{v.scale[0], v.scale[1], v.scale[2]};
  v.size = 0;
  const int n = m.point_size();
  auto points = std::make_shared<Points>();
  const auto add = [&](int i) {
    points->Add({m.point(i).x(), m.point(i).y(), m.point(i).z()});
    if (m.materials_size() == n) {
      float c[4];
      ReadColor(m.materials(i), c);
      points->colors.insert(points->colors.end(), c, c + 4);
    }
  };
  switch (m.type()) {
    case Message::NONE:
      // Only the pose or the colour is new.
      return v.kind != 0;
    case Message::POINTS:
      v.kind = RS_MARKER_POINTS;
      v.size = m.has_scale() ? given[0] : 0.05;
      std::fill_n(v.scale, 3, 1.0);
      for (int i = 0; i < n; ++i) add(i);
      break;
    case Message::LINE_LIST:
      v.kind = RS_MARKER_LINES;
      for (int i = 0; i + 1 < n; i += 2) add(i), add(i + 1);
      break;
    case Message::LINE_STRIP:
      v.kind = RS_MARKER_LINES;
      for (int i = 0; i + 1 < n; ++i) add(i), add(i + 1);
      break;
    case Message::TRIANGLE_LIST:
      v.kind = RS_MARKER_SOLID;
      for (int i = 0; i + 2 < n; i += 3) add(i), add(i + 1), add(i + 2);
      break;
    case Message::TRIANGLE_FAN:
      v.kind = RS_MARKER_SOLID;
      for (int i = 1; i + 1 < n; ++i) add(0), add(i), add(i + 1);
      break;
    case Message::TRIANGLE_STRIP:
      v.kind = RS_MARKER_SOLID;
      for (int i = 0; i + 2 < n; ++i) add(i), add(i + 1 + i % 2), add(i + 2 - i % 2);
      break;
    case Message::TEXT:
      v.kind = RS_MARKER_TEXT;
      v.size = m.has_scale() ? given[2] : 1;
      mark.text = std::make_shared<std::string>(m.text());
      mark.points = nullptr;
      v.shape = std::hash<std::string>{}(m.text());
      return true;
    default:
      v.kind = RS_MARKER_SOLID;
      mark.points = Shape(m.type());
      v.shape = mark.points->stamp;
      return true;
  }
  for (const float x : points->at)
    if (!std::isfinite(x)) return false;
  points->stamp = Hash(points->colors, Hash(points->at, 0xcbf29ce484222325ULL)) | (1ULL << 63);
  v.shape = points->stamp;
  mark.points = std::move(points);
  return true;
}

}  // namespace

struct MarkerBoard::Impl {
  std::mutex mutex;
  std::map<std::string, std::map<uint64_t, Mark>> marks;
  uint64_t version = 1, last_id = 0;
  int64_t now = 0;
  gz::transport::Node node;  // the last member, so that its calls end first

  void Take(const Message &m) {
    std::lock_guard lock(mutex);
    if (m.action() == Message::DELETE_ALL) {
      if (m.ns().empty()) marks.clear();
      else marks.erase(m.ns());
    } else if (m.action() == Message::DELETE_MARKER) {
      if (const auto group = marks.find(m.ns()); group != marks.end()) {
        group->second.erase(m.id());
        if (group->second.empty()) marks.erase(group);
      }
    } else {
      auto &group = marks[m.ns()];
      uint64_t id = m.id();
      if (!id)
        for (id = 1ULL << 31; group.count(id);) ++id;
      const auto known = group.find(id);
      Mark mark = known != group.end() ? known->second : Mark{};
      if (known == group.end()) {
        mark.view.id = ++last_id;
        mark.view.pose.q[0] = 1;
        std::fill_n(mark.view.scale, 3, 1.0);
        std::fill_n(mark.view.color, 4, 1.f);
      }
      if (!Fill(m, mark)) {
        std::fprintf(stderr, "[robosim] a marker without a shape or with numbers that are not finite was left out\n");
        if (group.empty()) marks.erase(m.ns());
        return;
      }
      mark.lifetime = m.lifetime().sec() * 1'000'000'000LL + m.lifetime().nsec();
      mark.until = mark.lifetime > 0 ? now + mark.lifetime : 0;
      group[id] = std::move(mark);
    }
    ++version;
  }
};

MarkerBoard::MarkerBoard() : impl_(std::make_unique<Impl>()) {
  Impl *board = impl_.get();
  std::function<void(const Message &)> one = [board](const Message &m) { board->Take(m); };
  std::function<bool(const gz::msgs::Marker_V &, gz::msgs::Boolean &)> many = [board](const gz::msgs::Marker_V &all, gz::msgs::Boolean &reply) {
    for (const auto &m : all.marker()) board->Take(m);
    reply.set_data(true);
    return true;
  };
  std::function<bool(gz::msgs::Marker_V &)> list = [board](gz::msgs::Marker_V &reply) {
    std::lock_guard lock(board->mutex);
    for (const auto &[name, group] : board->marks)
      for (const auto &[id, mark] : group) {
        auto *m = reply.add_marker();
        m->set_ns(name), m->set_id(id);
      }
    return true;
  };
  board->node.Advertise("/marker", one);
  board->node.Advertise("/marker_array", many);
  board->node.Advertise("/marker/list", list);
}

MarkerBoard::~MarkerBoard() = default;

std::unique_ptr<MarkerSet> MarkerBoard::Get(uint64_t seen, int64_t time, const std::vector<rs_entity> &entities) const {
  std::lock_guard lock(impl_->mutex);
  const bool rewound = time < impl_->now;
  impl_->now = time;
  for (auto group = impl_->marks.begin(); group != impl_->marks.end();) {
    for (auto m = group->second.begin(); m != group->second.end();) {
      const bool over = m->second.until > 0 && (time >= m->second.until || rewound);
      if (over) ++impl_->version;
      m = over ? group->second.erase(m) : std::next(m);
    }
    group = group->second.empty() ? impl_->marks.erase(group) : std::next(group);
  }
  if (impl_->version == seen) return nullptr;
  auto out = std::make_unique<MarkerSet>();
  std::unordered_map<rs_id, const rs_entity *> by_id;
  const auto find = [&](const std::string &name) -> rs_id {  // "box", or "box::link::visual"
    if (by_id.empty())
      for (const auto &e : entities) by_id[e.id] = &e;
    for (const auto &e : entities) {
      std::string full = e.name;
      if (full == name) return e.id;
      for (rs_id up = e.parent; up;) {
        const auto parent = by_id.find(up);
        if (parent == by_id.end()) break;
        full = std::string(parent->second->name) + "::" + full;
        up = parent->second->parent;
      }
      if (full == name) return e.id;
    }
    return 0;
  };
  for (const auto &[name, group] : impl_->marks)
    for (const auto &[id, mark] : group) {
      rs_marker v = mark.view;
      if (!mark.parent.empty()) v.parent = find(mark.parent);
      if (mark.points) {
        v.point_count = mark.points->at.size() / 3;
        v.points = mark.points->at.data();
        v.colors = mark.points->colors.empty() ? nullptr : mark.points->colors.data();
        out->kept.push_back(mark.points);
      }
      v.text = "";
      if (mark.text) v.text = mark.text->c_str(), out->kept.push_back(mark.text);
      out->markers.push_back(v);
    }
  out->view = {impl_->version, out->markers.size(), out->markers.data()};
  return out;
}

}  // namespace robosim

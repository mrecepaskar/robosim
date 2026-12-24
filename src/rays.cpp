#include "rays.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <deque>
#include <map>
#include <mutex>
#include <numeric>
#include <unordered_map>
#include <utility>

#include <gz/common/Image.hh>

#include "terrain.hpp"

namespace robosim {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kEndlessPlane = 20.0;  // metres; hosts draw such planes to the horizon

Vec3 Sub(const Vec3 &a, const Vec3 &b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vec3 Cross(const Vec3 &a, const Vec3 &b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
double Dot(const Vec3 &a, const Vec3 &b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }


double Pick(double a, double b, double tmin, double tmax) {
  if (a >= tmin && a < tmax) return a;
  if (b >= tmin && b < tmax) return b;
  return kInf;
}

}  // namespace

void Box3::Add(const Vec3 &p) {
  for (int k = 0; k < 3; ++k) lo[k] = std::min(lo[k], p[k]), hi[k] = std::max(hi[k], p[k]);
}
void Box3::Add(const Box3 &b) { Add(b.lo), Add(b.hi); }

void Bvh::Build(const std::vector<Box3> &items) {
  nodes_.clear();
  order_.resize(items.size());
  std::iota(order_.begin(), order_.end(), 0u);
  if (items.empty()) return;
  nodes_.reserve(items.size() * 2);
  Node root;
  root.count = static_cast<uint32_t>(items.size());
  for (const auto &b : items) root.box.Add(b);
  nodes_.push_back(root);
  Split(0, items, 0);
}

void Bvh::Split(uint32_t index, const std::vector<Box3> &items, int depth) {
  const uint32_t first = nodes_[index].first, count = nodes_[index].count;
  if (count <= 4 || depth > 48) return;
  const auto centre = [&](uint32_t i, int k) { return items[i].lo[k] + items[i].hi[k]; };
  Box3 centres;
  for (uint32_t i = first; i < first + count; ++i)
    centres.Add(Vec3{centre(order_[i], 0), centre(order_[i], 1), centre(order_[i], 2)});
  int axis = 0;
  for (int k = 1; k < 3; ++k)
    if (centres.hi[k] - centres.lo[k] > centres.hi[axis] - centres.lo[axis]) axis = k;
  const double lo = centres.lo[axis], width = centres.hi[axis] - lo;
  if (width <= 0) return;

  // Surface area heuristic over a few bins.
  constexpr int kBins = 12;
  Box3 boxes[kBins];
  uint32_t counts[kBins] = {};
  const auto bin = [&](uint32_t i) {
    return std::min(kBins - 1, static_cast<int>((centre(i, axis) - lo) / width * kBins));
  };
  for (uint32_t i = first; i < first + count; ++i) boxes[bin(order_[i])].Add(items[order_[i]]), ++counts[bin(order_[i])];
  const auto area = [](const Box3 &b) {
    const Vec3 s = Sub(b.hi, b.lo);
    return s[0] < 0 ? 0 : s[0] * s[1] + s[1] * s[2] + s[2] * s[0];
  };
  double best = kInf;
  int cut = 0;
  for (int c = 1; c < kBins; ++c) {
    Box3 left, right;
    uint32_t nl = 0, nr = 0;
    for (int b = 0; b < kBins; ++b)
      if (counts[b]) (b < c ? left : right).Add(boxes[b]), (b < c ? nl : nr) += counts[b];
    const double cost = area(left) * nl + area(right) * nr;
    if (nl && nr && cost < best) best = cost, cut = c;
  }
  if (best == kInf) return;
  const auto middle = std::partition(order_.begin() + first, order_.begin() + first + count,
                                     [&](uint32_t i) { return bin(i) < cut; });
  Node left, right;
  left.first = first;
  left.count = static_cast<uint32_t>(middle - (order_.begin() + first));
  right.first = first + left.count;
  right.count = count - left.count;
  for (Node *n : {&left, &right})
    for (uint32_t i = n->first; i < n->first + n->count; ++i) n->box.Add(items[order_[i]]);
  const auto child = static_cast<uint32_t>(nodes_.size());
  nodes_.push_back(left);
  nodes_.push_back(right);
  nodes_[index].first = child;
  nodes_[index].count = 0;
  Split(child, items, depth + 1);
  Split(child + 1, items, depth + 1);
}

struct TriangleMesh {
  std::vector<std::array<Vec3, 3>> triangles;
  std::vector<std::array<float, 6>> uvs;  // empty when the file has none
  Bvh bvh;
};

struct Alpha {
  uint32_t width = 0, height = 0;
  std::vector<uint8_t> values;
  bool Solid(double u, double v) const {
    u -= std::floor(u), v -= std::floor(v);
    const auto x = std::min(static_cast<uint32_t>(u * width), width - 1), y = std::min(static_cast<uint32_t>(v * height), height - 1);
    return values[size_t{y} * width + x] >= 85;  // a third, as in the picture
  }
};

namespace {
// NULL when the image has no holes.
std::shared_ptr<const Alpha> ReadAlpha(const std::string &file) {
  if (file.size() < 4 || file.substr(file.size() - 4) != ".png") return nullptr;
  static std::mutex mutex;
  static std::map<std::string, std::shared_ptr<const Alpha>> cache;
  std::lock_guard lock(mutex);
  const auto [at, fresh] = cache.try_emplace(file);
  if (!fresh) return at->second;
  const gz::common::Image image(file);
  if (!image.Valid() || image.PixelFormat() != gz::common::Image::RGBA_INT8) return nullptr;
  const auto data = image.Data();
  auto out = std::make_shared<Alpha>();
  out->width = image.Width(), out->height = image.Height();
  const size_t pitch = data.size() / std::max(1u, out->height);
  bool holes = false;
  for (uint32_t y = 0; y < out->height; ++y)
    for (uint32_t x = 0; x < out->width; ++x) {
      out->values.push_back(data[y * pitch + 4 * size_t{x} + 3]);
      holes |= out->values.back() < 85;
    }
  if (holes) at->second = out;
  return at->second;
}

std::shared_ptr<const TriangleMesh> ReadMesh(const rs_visual &v, uint32_t frame = 0) {
  const std::string file = v.frames ? std::string(v.mesh) + ':' + std::to_string(frame) : v.mesh;
  static std::mutex mutex;
  static std::map<std::string, std::weak_ptr<const TriangleMesh>> cache;
  std::lock_guard lock(mutex);
  auto &known = cache[file + '|' + v.submesh + '|' + std::to_string(v.center_submesh)];
  if (auto mesh = known.lock()) return mesh;
  char err[256] = "";
  const rs_mesh *source = rs_mesh_load(file.c_str(), v.submesh, v.center_submesh, err, sizeof err);
  if (!source) {
    std::fprintf(stderr, "[robosim] rays pass through %s: %s\n", file.c_str(), err);
    return nullptr;
  }
  auto mesh = std::make_shared<TriangleMesh>();
  std::vector<Box3> boxes;
  for (size_t s = 0; s < source->submesh_count; ++s) {
    const rs_submesh &part = source->submeshes[s];
    for (size_t i = 0; i + 2 < part.index_count; i += 3) {
      std::array<Vec3, 3> t;
      std::array<float, 6> uv{};
      Box3 box;
      for (int c = 0; c < 3; ++c) {
        const float *p = part.positions + 3 * size_t{part.indices[i + c]};
        t[c] = {p[0], p[1], p[2]};
        box.Add(t[c]);
        if (part.uvs) uv[2 * c] = part.uvs[2 * size_t{part.indices[i + c]}], uv[2 * c + 1] = part.uvs[2 * size_t{part.indices[i + c]} + 1];
      }
      mesh->triangles.push_back(t);
      mesh->uvs.push_back(uv);
      boxes.push_back(box);
    }
  }
  rs_mesh_free(source);
  mesh->bvh.Build(boxes);
  known = mesh;
  if (v.frames) {
    // Steps come again and again, so the last ones are kept; about 3 MB each for a person.
    static std::deque<std::shared_ptr<const TriangleMesh>> recent;
    recent.push_back(mesh);
    if (recent.size() > 120) recent.pop_front();
    if (cache.size() > 1000)
      for (auto e = cache.begin(); e != cache.end();) e = e->second.expired() ? cache.erase(e) : std::next(e);
  }
  return mesh;
}
}  // namespace

std::array<double, 9> RotationOf(const double q[4]) {
  const double w = q[0], x = q[1], y = q[2], z = q[3];
  return {1 - 2 * (y * y + z * z), 2 * (x * y - w * z),     2 * (x * z + w * y),
          2 * (x * y + w * z),     1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
          2 * (x * z - w * y),     2 * (y * z + w * x),     1 - 2 * (x * x + y * y)};
}
Vec3 Rotate(const std::array<double, 9> &r, const Vec3 &v) {
  return {r[0] * v[0] + r[1] * v[1] + r[2] * v[2], r[3] * v[0] + r[4] * v[1] + r[5] * v[2],
          r[6] * v[0] + r[7] * v[1] + r[8] * v[2]};
}

RayScene::RayScene(const std::vector<rs_visual> &visuals) : visuals_(visuals) {
  for (uint32_t i = 0; i < visuals_.size(); ++i) {
    const rs_visual &v = visuals_[i];
    Item item;
    item.visual = i;
    item.size = {v.size[0], v.size[1], v.size[2]};
    if (v.shape == RS_SHAPE_UNSUPPORTED) continue;
    if (v.shape == RS_SHAPE_HEIGHTMAP) {
      try {
        item.ground = ReadHeights(v);
        item.size = {item.ground->size[0], item.ground->size[1], 0};
      } catch (const std::exception &e) {
        std::fprintf(stderr, "[robosim] rays pass through the ground: %s\n", e.what());
        continue;
      }
    }
    if (v.shape == RS_SHAPE_MESH) {
      if (!(item.mesh = ReadMesh(v))) continue;
      item.alpha = ReadAlpha(v.albedo_map);
      std::vector<rs_instance> copies(rs_mesh_instances(v.mesh, nullptr, 0));
      if (!copies.empty()) {
        rs_mesh_instances(v.mesh, copies.data(), copies.size());
        item.copy = true;
        for (const auto &c : copies) {
          item.local = {c.x, c.y, c.z};
          item.yaw = c.yaw;
          for (int k = 0; k < 3; ++k) item.size[k] = v.size[k] * c.scale;
          items_.push_back(item);
        }
        continue;
      }
    }
    item.endless = v.shape == RS_SHAPE_PLANE && std::min(v.size[0], v.size[1]) >= kEndlessPlane;
    items_.push_back(std::move(item));
  }
  for (uint32_t i = 0; i < items_.size(); ++i) {
    if (!i || items_[i].visual != items_[i - 1].visual) groups_.push_back({i, 0, {}, false, false, 0});
    ++groups_.back().count;
  }
}

void RayScene::Move(const std::vector<rs_entity_pose> &poses) {
  std::unordered_map<rs_id, const rs_entity_pose *> at;
  for (const auto &p : poses) at[p.id] = &p;
  bool sort = false;
  for (Group &group : groups_) {
    const auto found = at.find(visuals_[items_[group.first].visual].id);
    const bool present = found != at.end();
    const rs_visual &visual = visuals_[items_[group.first].visual];
    const bool other = present && visual.frames && found->second->frame != group.frame && found->second->frame < visual.frames;
    if (other) {
      group.frame = found->second->frame;
      if (auto mesh = ReadMesh(visual, group.frame)) items_[group.first].mesh = mesh;
    }
    const bool moved = other || (present && !(std::equal(group.pose.p, group.pose.p + 3, found->second->pose.p) &&
                                              std::equal(group.pose.q, group.pose.q + 4, found->second->pose.q)));
    if (present != group.present) sort = true;
    else if (moved && !group.moves) sort = group.moves = true;
    group.present = present;
    if (!moved) continue;
    group.pose = found->second->pose;
    for (uint32_t i = group.first; i < group.first + group.count; ++i) Place(items_[i], group.pose);
  }
  if (sort) {
    endless_.clear();
    for (const Group &group : groups_)
      if (group.present && items_[group.first].endless) endless_.push_back(group.first);
    Collect(still_, false);
  }
  Collect(moving_, true);
}

void RayScene::Collect(Set &set, bool moving) const {
  set.items.clear();
  std::vector<Box3> boxes;
  for (const Group &group : groups_) {
    if (!group.present || group.moves != moving || items_[group.first].endless) continue;
    for (uint32_t i = group.first; i < group.first + group.count; ++i) set.items.push_back(i), boxes.push_back(items_[i].box);
  }
  set.bvh.Build(boxes);
}

void RayScene::Place(Item &item, const rs_pose &pose) const {
  item.position = {pose.p[0], pose.p[1], pose.p[2]};
  item.rotation = RotationOf(pose.q);
  if (item.copy) {
    const Vec3 p = Rotate(item.rotation, item.local);
    for (int k = 0; k < 3; ++k) item.position[k] += p[k];
    const auto r = item.rotation;
    const double c = std::cos(item.yaw), n = std::sin(item.yaw);
    for (int k = 0; k < 9; k += 3) item.rotation[k] = r[k] * c + r[k + 1] * n, item.rotation[k + 1] = r[k + 1] * c - r[k] * n;
  }
  if (item.endless) return;
  const auto &s = item.size;
  Box3 local;
  switch (visuals_[item.visual].shape) {
    case RS_SHAPE_BOX: local = {{-s[0] / 2, -s[1] / 2, -s[2] / 2}, {s[0] / 2, s[1] / 2, s[2] / 2}}; break;
    case RS_SHAPE_SPHERE: local = {{-s[0], -s[0], -s[0]}, {s[0], s[0], s[0]}}; break;
    case RS_SHAPE_CYLINDER: local = {{-s[0], -s[0], -s[1] / 2}, {s[0], s[0], s[1] / 2}}; break;
    case RS_SHAPE_PLANE: local = {{-s[0] / 2, -s[1] / 2, 0}, {s[0] / 2, s[1] / 2, 0}}; break;
    case RS_SHAPE_HEIGHTMAP: {
      const double *at0 = visuals_[item.visual].offset;
      local = {{at0[0] - s[0] / 2, at0[1] - s[1] / 2, at0[2] + item.ground->lowest},
               {at0[0] + s[0] / 2, at0[1] + s[1] / 2, at0[2] + item.ground->highest}};
      break;
    }
    default: {
      const Box3 b = item.mesh->bvh.Bounds();
      local.Add(Vec3{b.lo[0] * s[0], b.lo[1] * s[1], b.lo[2] * s[2]});
      local.Add(Vec3{b.hi[0] * s[0], b.hi[1] * s[1], b.hi[2] * s[2]});
    }
  }
  Box3 &world = item.box = {};
  for (int c = 0; c < 8; ++c) {
    const Vec3 corner = Rotate(item.rotation, {c & 1 ? local.hi[0] : local.lo[0], c & 2 ? local.hi[1] : local.lo[1],
                                               c & 4 ? local.hi[2] : local.lo[2]});
    world.Add(Vec3{corner[0] + item.position[0], corner[1] + item.position[1], corner[2] + item.position[2]});
  }
}

double RayScene::Cast(const Vec3 &o, const Vec3 &d, double tmin, double tmax, rs_id *hit, bool leaves, double *facing) const {
  const Item *last = nullptr;
  const auto nearer = [&](const Item &item, double limit) {
    if (item.alpha && !leaves) return limit;
    const double t = CastItem(item, o, d, tmin, limit);
    if (t >= limit) return limit;
    if (hit) *hit = visuals_[item.visual].id;
    last = &item;
    return t;
  };
  double best = tmax;
  for (const Set *set : {&still_, &moving_})
    best = set->bvh.Cast(o, d, tmin, best, [&](uint32_t i, double t) { return nearer(items_[set->items[i]], t); });
  for (uint32_t i : endless_) best = nearer(items_[i], best);
  if (facing) {
    *facing = 0;
    if (last) {
      // Two more rays close by, at the same shape, tell how the surface lies.
      const auto cross = [](const Vec3 &a, const Vec3 &b) { return Vec3{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; };
      const auto beside = [&](const Vec3 &to, Vec3 &way) {
        const double scale = 2e-4 / std::sqrt(Dot(to, to));
        for (int k = 0; k < 3; ++k) way[k] = d[k] + scale * to[k];
        const double length = std::sqrt(Dot(way, way));
        for (double &v : way) v /= length;
        const double t = CastItem(*last, o, way, tmin, 2 * tmax);
        for (int k = 0; k < 3; ++k) way[k] = way[k] * t - d[k] * best;
        return std::isfinite(t);
      };
      const Vec3 right = cross(d, std::fabs(d[2]) < 0.9 ? Vec3{0, 0, 1} : Vec3{1, 0, 0});
      Vec3 a, b;
      if (beside(right, a) && beside(cross(d, right), b)) {
        const Vec3 normal = cross(a, b);
        const double length = std::sqrt(Dot(normal, normal));
        if (length > 0) *facing = std::fabs(Dot(normal, d)) / length;
      }
    }
  }
  return best < tmax ? best : kInf;
}

Box3 RayScene::Bounds(rs_id visual) const {
  Box3 all;
  for (const Group &group : groups_) {
    if (!group.count || !group.present || visuals_[items_[group.first].visual].id != visual || items_[group.first].endless) continue;
    for (uint32_t i = group.first; i < group.first + group.count; ++i) all.Add(items_[i].box);
  }
  return all;
}

std::vector<Vec3> RayScene::Outline(rs_id visual) const {
  std::vector<Vec3> out;
  for (const Group &group : groups_) {
    if (!group.present || visuals_[items_[group.first].visual].id != visual || items_[group.first].endless) continue;
    for (uint32_t i = group.first; i < group.first + group.count; ++i) {
      const Item &item = items_[i];
      const auto &s = item.size;
      const auto add = [&](double x, double y, double z) {
        const Vec3 p = Rotate(item.rotation, {x, y, z});
        out.push_back({p[0] + item.position[0], p[1] + item.position[1], p[2] + item.position[2]});
      };
      constexpr int kRound = 32;
      switch (visuals_[item.visual].shape) {
        case RS_SHAPE_HEIGHTMAP: break;
        case RS_SHAPE_BOX:
        case RS_SHAPE_PLANE: {
          const double z = visuals_[item.visual].shape == RS_SHAPE_BOX ? s[2] / 2 : 0;
          for (int c = 0; c < 8; ++c) add(c & 1 ? s[0] / 2 : -s[0] / 2, c & 2 ? s[1] / 2 : -s[1] / 2, c & 4 ? z : -z);
          break;
        }
        case RS_SHAPE_CYLINDER:
          for (int a = 0; a < kRound; ++a)
            for (const double z : {-s[1] / 2, s[1] / 2}) add(s[0] * std::cos(2 * M_PI * a / kRound), s[0] * std::sin(2 * M_PI * a / kRound), z);
          break;
        case RS_SHAPE_SPHERE:
          for (int b = 0; b <= kRound / 2; ++b)
            for (int a = 0; a < kRound; ++a) {
              const double up = M_PI * (static_cast<double>(b) / (kRound / 2) - 0.5), turn = 2 * M_PI * a / kRound;
              add(s[0] * std::cos(up) * std::cos(turn), s[0] * std::cos(up) * std::sin(turn), s[0] * std::sin(up));
            }
          break;
        default:
          for (const auto &t : item.mesh->triangles)
            for (const Vec3 &p : t) add(p[0] * s[0], p[1] * s[1], p[2] * s[2]);
      }
    }
  }
  return out;
}

namespace {
// Walks from cell to cell of the grid; o is relative to the middle of the ground.
double CastGround(const Heights &h, const Vec3 &size, Vec3 o, const Vec3 &d, double tmin, double tmax) {
  double near = tmin, far = tmax;
  if (!Clip({-size[0] / 2, -size[1] / 2, h.lowest - 1e-3}, {size[0] / 2, size[1] / 2, h.highest + 1e-3}, o, d, near, far)) return kInf;
  const double cell[2] = {size[0] / (h.columns - 1), size[1] / (h.rows - 1)};
  const int64_t last[2] = {int64_t{h.columns} - 2, int64_t{h.rows} - 2};
  int64_t at[2];
  int step[2];
  double next[2], across[2];
  for (int k = 0; k < 2; ++k) {
    o[k] += size[k] / 2;
    at[k] = std::clamp(static_cast<int64_t>(std::floor((o[k] + near * d[k]) / cell[k])), int64_t{0}, last[k]);
    step[k] = d[k] > 0 ? 1 : -1;
    across[k] = d[k] != 0 ? cell[k] / std::fabs(d[k]) : kInf;
    next[k] = d[k] != 0 ? (static_cast<double>(at[k] + (d[k] > 0)) * cell[k] - o[k]) / d[k] : kInf;
  }
  while (true) {
    const double x = static_cast<double>(at[0]) * cell[0], y = static_cast<double>(at[1]) * cell[1];
    const auto i = static_cast<uint32_t>(at[0]), j = static_cast<uint32_t>(at[1]);
    const double z00 = h.At(i, j), z10 = h.At(i + 1, j), z01 = h.At(i, j + 1), z11 = h.At(i + 1, j + 1);
    double best = kInf;
    for (int half = 0; half < 2; ++half) {
      // Heights over the plane of this half of the cell, in cell units.
      const double u0 = (o[0] - x) / cell[0], v0 = (o[1] - y) / cell[1], du = d[0] / cell[0], dv = d[1] / cell[1];
      // Half 0 has the corner (1, 0), half 1 the corner (0, 1).
      const double base = z00, gu = half ? z11 - z01 : z10 - z00, gv = half ? z01 - z00 : z11 - z10;
      const double fall = d[2] - gu * du - gv * dv;
      if (fall == 0) continue;
      const double t = (base + gu * u0 + gv * v0 - o[2]) / fall, u = u0 + t * du, v = v0 + t * dv;
      constexpr double e = 1e-9;
      if (t < tmin || t >= std::min(best, tmax) || u < -e || v < -e || u > 1 + e || v > 1 + e) continue;
      if (half ? v >= u - e : u >= v - e) best = t;
    }
    if (best < kInf) return best;
    const int k = next[0] < next[1] ? 0 : 1;
    if (next[k] > far) return kInf;
    at[k] += step[k];
    if (at[k] < 0 || at[k] > last[k]) return kInf;
    next[k] += across[k];
  }
}
}  // namespace

double RayScene::CastItem(const Item &item, const Vec3 &origin, const Vec3 &dir, double tmin, double tmax) const {
  // Into the frame of the shape; distances along the ray stay the same.
  const auto &r = item.rotation;
  const std::array<double, 9> inverse{r[0], r[3], r[6], r[1], r[4], r[7], r[2], r[5], r[8]};
  Vec3 o = Rotate(inverse, Sub(origin, item.position)), d = Rotate(inverse, dir);
  const auto &s = item.size;
  switch (visuals_[item.visual].shape) {
    case RS_SHAPE_BOX: {
      double near = -kInf, far = kInf;
      if (!Clip({-s[0] / 2, -s[1] / 2, -s[2] / 2}, {s[0] / 2, s[1] / 2, s[2] / 2}, o, d, near, far)) return kInf;
      return Pick(near, far, tmin, tmax);
    }
    case RS_SHAPE_SPHERE: {
      const double b = Dot(o, d), q = b * b - Dot(o, o) + s[0] * s[0];
      if (q < 0) return kInf;
      return Pick(-b - std::sqrt(q), -b + std::sqrt(q), tmin, tmax);
    }
    case RS_SHAPE_CYLINDER: {
      double near = -kInf, far = kInf;
      if (d[2] == 0) {
        if (std::fabs(o[2]) > s[1] / 2) return kInf;
      } else {
        near = (-s[1] / 2 - o[2]) / d[2], far = (s[1] / 2 - o[2]) / d[2];
        if (near > far) std::swap(near, far);
      }
      const double a = d[0] * d[0] + d[1] * d[1], b = o[0] * d[0] + o[1] * d[1];
      const double c = o[0] * o[0] + o[1] * o[1] - s[0] * s[0];
      if (a < 1e-18) {
        if (c > 0) return kInf;
      } else {
        const double q = b * b - a * c;
        if (q < 0) return kInf;
        near = std::max(near, (-b - std::sqrt(q)) / a), far = std::min(far, (-b + std::sqrt(q)) / a);
      }
      return near > far ? kInf : Pick(near, far, tmin, tmax);
    }
    case RS_SHAPE_PLANE: {
      if (d[2] == 0) return kInf;
      const double t = -o[2] / d[2];
      if (t < tmin || t >= tmax) return kInf;
      if (!item.endless && (std::fabs(o[0] + t * d[0]) > s[0] / 2 || std::fabs(o[1] + t * d[1]) > s[1] / 2)) return kInf;
      return t;
    }
    case RS_SHAPE_HEIGHTMAP: {
      const double *offset = visuals_[item.visual].offset;
      for (int k = 0; k < 3; ++k) o[k] -= offset[k];
      return CastGround(*item.ground, s, o, d, tmin, tmax);
    }
    default: break;
  }
  for (int k = 0; k < 3; ++k) {
    if (s[k] == 0) return kInf;
    o[k] /= s[k], d[k] /= s[k];
  }
  const double t = item.mesh->bvh.Cast(o, d, tmin, tmax, [&](uint32_t i, double limit) {
    const auto &tri = item.mesh->triangles[i];
    const Vec3 e1 = Sub(tri[1], tri[0]), e2 = Sub(tri[2], tri[0]), p = Cross(d, e2);
    const double det = Dot(e1, p);
    if (det == 0) return limit;
    const Vec3 from = Sub(o, tri[0]), q = Cross(from, e1);
    const double u = Dot(from, p) / det, v = Dot(d, q) / det, hit = Dot(e2, q) / det;
    if (!(u >= 0 && v >= 0 && u + v <= 1 && hit >= tmin && hit < limit)) return limit;
    if (item.alpha) {
      const auto &uv = item.mesh->uvs[i];
      if (!item.alpha->Solid(uv[0] + u * (uv[2] - uv[0]) + v * (uv[4] - uv[0]), uv[1] + u * (uv[3] - uv[1]) + v * (uv[5] - uv[1]))) return limit;
    }
    return hit;
  });
  return t < tmax ? t : kInf;
}

}  // namespace robosim

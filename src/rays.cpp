#include "rays.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <mutex>
#include <numeric>
#include <unordered_map>
#include <utility>

namespace robosim {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kEndlessPlane = 20.0;  // metres; hosts draw such planes to the horizon

Vec3 Sub(const Vec3 &a, const Vec3 &b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vec3 Cross(const Vec3 &a, const Vec3 &b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
double Dot(const Vec3 &a, const Vec3 &b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

// The part of the ray inside the box; false when it misses.
bool Clip(const Vec3 &lo, const Vec3 &hi, const Vec3 &o, const Vec3 &d, double &near, double &far) {
  for (int k = 0; k < 3; ++k) {
    if (d[k] == 0) {
      if (o[k] < lo[k] || o[k] > hi[k]) return false;
      continue;
    }
    double a = (lo[k] - o[k]) / d[k], b = (hi[k] - o[k]) / d[k];
    if (a > b) std::swap(a, b);
    near = std::max(near, a);
    far = std::min(far, b);
    if (near > far) return false;
  }
  return true;
}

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

template <typename F>
double Bvh::Cast(const Vec3 &o, const Vec3 &d, double tmin, double tmax, F &&hit) const {
  if (nodes_.empty()) return tmax;
  std::pair<uint32_t, double> stack[128];
  int top = 0;
  const auto push = [&](uint32_t i) {
    double near = tmin, far = tmax;
    if (Clip(nodes_[i].box.lo, nodes_[i].box.hi, o, d, near, far)) stack[top++] = {i, near};
  };
  push(0);
  while (top) {
    const auto [index, entry] = stack[--top];
    if (entry > tmax) continue;
    const Node &node = nodes_[index];
    if (node.count) {
      for (uint32_t i = node.first; i < node.first + node.count; ++i) tmax = hit(order_[i], tmax);
      continue;
    }
    push(node.first);
    push(node.first + 1);
    if (top >= 2 && stack[top - 1].first == node.first + 1 && stack[top - 2].first == node.first &&
        stack[top - 1].second > stack[top - 2].second)
      std::swap(stack[top - 1], stack[top - 2]);
  }
  return tmax;
}

struct TriangleMesh {
  std::vector<std::array<Vec3, 3>> triangles;
  Bvh bvh;
};

namespace {
std::shared_ptr<const TriangleMesh> ReadMesh(const rs_visual &v) {
  static std::mutex mutex;
  static std::map<std::string, std::weak_ptr<const TriangleMesh>> cache;
  std::lock_guard lock(mutex);
  auto &known = cache[std::string(v.mesh) + '|' + v.submesh + '|' + std::to_string(v.center_submesh)];
  if (auto mesh = known.lock()) return mesh;
  char err[256] = "";
  const rs_mesh *source = rs_mesh_load(v.mesh, v.submesh, v.center_submesh, err, sizeof err);
  if (!source) {
    std::fprintf(stderr, "[robosim] rays pass through %s: %s\n", v.mesh, err);
    return nullptr;
  }
  auto mesh = std::make_shared<TriangleMesh>();
  std::vector<Box3> boxes;
  for (size_t s = 0; s < source->submesh_count; ++s) {
    const rs_submesh &part = source->submeshes[s];
    for (size_t i = 0; i + 2 < part.index_count; i += 3) {
      std::array<Vec3, 3> t;
      Box3 box;
      for (int c = 0; c < 3; ++c) {
        const float *p = part.positions + 3 * size_t{part.indices[i + c]};
        t[c] = {p[0], p[1], p[2]};
        box.Add(t[c]);
      }
      mesh->triangles.push_back(t);
      boxes.push_back(box);
    }
  }
  rs_mesh_free(source);
  mesh->bvh.Build(boxes);
  known = mesh;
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

RayScene::RayScene(const std::vector<rs_visual> &visuals) {
  for (const auto &v : visuals) {
    Item item;
    item.visual = v;
    if (v.shape == RS_SHAPE_UNSUPPORTED) continue;
    if (v.shape == RS_SHAPE_MESH && !(item.mesh = ReadMesh(v))) continue;
    item.endless = v.shape == RS_SHAPE_PLANE && std::min(v.size[0], v.size[1]) >= kEndlessPlane;
    items_.push_back(std::move(item));
  }
}

void RayScene::Move(const std::vector<rs_entity_pose> &poses) {
  std::unordered_map<rs_id, const rs_pose *> at;
  for (const auto &p : poses) at[p.id] = &p.pose;
  bounded_.clear();
  endless_.clear();
  std::vector<Box3> boxes;
  for (uint32_t i = 0; i < items_.size(); ++i) {
    Item &item = items_[i];
    const auto found = at.find(item.visual.id);
    if (found == at.end()) continue;
    item.position = {found->second->p[0], found->second->p[1], found->second->p[2]};
    item.rotation = RotationOf(found->second->q);
    if (item.endless) {
      endless_.push_back(i);
      continue;
    }
    const double *s = item.visual.size;
    Box3 local;
    switch (item.visual.shape) {
      case RS_SHAPE_BOX: local = {{-s[0] / 2, -s[1] / 2, -s[2] / 2}, {s[0] / 2, s[1] / 2, s[2] / 2}}; break;
      case RS_SHAPE_SPHERE: local = {{-s[0], -s[0], -s[0]}, {s[0], s[0], s[0]}}; break;
      case RS_SHAPE_CYLINDER: local = {{-s[0], -s[0], -s[1] / 2}, {s[0], s[0], s[1] / 2}}; break;
      case RS_SHAPE_PLANE: local = {{-s[0] / 2, -s[1] / 2, 0}, {s[0] / 2, s[1] / 2, 0}}; break;
      default: {
        const Box3 b = item.mesh->bvh.Bounds();
        local.Add(Vec3{b.lo[0] * s[0], b.lo[1] * s[1], b.lo[2] * s[2]});
        local.Add(Vec3{b.hi[0] * s[0], b.hi[1] * s[1], b.hi[2] * s[2]});
      }
    }
    Box3 world;
    for (int c = 0; c < 8; ++c) {
      const Vec3 corner = Rotate(item.rotation, {c & 1 ? local.hi[0] : local.lo[0], c & 2 ? local.hi[1] : local.lo[1],
                                                 c & 4 ? local.hi[2] : local.lo[2]});
      world.Add(Vec3{corner[0] + item.position[0], corner[1] + item.position[1], corner[2] + item.position[2]});
    }
    bounded_.push_back(i);
    boxes.push_back(world);
  }
  bvh_.Build(boxes);
}

double RayScene::Cast(const Vec3 &o, const Vec3 &d, double tmin, double tmax, rs_id *hit) const {
  const auto nearer = [&](const Item &item, double limit) {
    const double t = CastItem(item, o, d, tmin, limit);
    if (t >= limit) return limit;
    if (hit) *hit = item.visual.id;
    return t;
  };
  double best = bvh_.Cast(o, d, tmin, tmax, [&](uint32_t i, double t) { return nearer(items_[bounded_[i]], t); });
  for (uint32_t i : endless_) best = nearer(items_[i], best);
  return best < tmax ? best : kInf;
}

double RayScene::CastItem(const Item &item, const Vec3 &origin, const Vec3 &dir, double tmin, double tmax) const {
  // Into the frame of the shape; distances along the ray stay the same.
  const auto &r = item.rotation;
  const std::array<double, 9> inverse{r[0], r[3], r[6], r[1], r[4], r[7], r[2], r[5], r[8]};
  Vec3 o = Rotate(inverse, Sub(origin, item.position)), d = Rotate(inverse, dir);
  const double *s = item.visual.size;
  switch (item.visual.shape) {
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
    return u >= 0 && v >= 0 && u + v <= 1 && hit >= tmin && hit < limit ? hit : limit;
  });
  return t < tmax ? t : kInf;
}

}  // namespace robosim

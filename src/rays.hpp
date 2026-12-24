// Ray casting against the drawn shapes of a scene. Exact and independent of any
// renderer, so that a LiDAR gives the same ranges with and without a window.
#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "robosim/core.h"

namespace robosim {

using Vec3 = std::array<double, 3>;

struct Box3 {
  Vec3 lo{1e300, 1e300, 1e300}, hi{-1e300, -1e300, -1e300};
  void Add(const Vec3 &p);
  void Add(const Box3 &b);
};

// Bounding volume hierarchy over any set of boxes.
class Bvh {
 public:
  void Build(const std::vector<Box3> &items);
  // Calls hit(item, tmax) for candidates, near ones first; it returns the new tmax.
  template <typename F>
  double Cast(const Vec3 &origin, const Vec3 &dir, double tmin, double tmax, F &&hit) const;
  Box3 Bounds() const { return nodes_.empty() ? Box3{} : nodes_[0].box; }

 private:
  struct Node {
    Box3 box;
    uint32_t first = 0, count = 0;  // leaf: items; inner: count = 0, children at first, first + 1
  };
  void Split(uint32_t node, const std::vector<Box3> &items, int depth);
  std::vector<Node> nodes_;
  std::vector<uint32_t> order_;
};

// The part of the ray inside the box; false when it misses.
inline bool Clip(const Vec3 &lo, const Vec3 &hi, const Vec3 &o, const Vec3 &d, double &near, double &far) {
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

struct TriangleMesh;
struct Alpha;
struct Heights;

class RayScene {
 public:
  // Reads the meshes, which are shared between scenes with the same file.
  explicit RayScene(const std::vector<rs_visual> &visuals);
  // Moves the shapes; `poses` must hold every visual, others are ignored.
  void Move(const std::vector<rs_entity_pose> &poses);
  // Distance to the first surface between tmin and tmax, or infinity. dir is a unit vector.
  // `hit` gets the visual, when there is one. Rain and snow fall through leaves.
  // `facing` gets the cosine between the ray and the normal of the surface, 0 at an edge.
  double Cast(const Vec3 &origin, const Vec3 &dir, double tmin, double tmax, rs_id *hit = nullptr, bool leaves = true, double *facing = nullptr) const;
  // A box in the world around a visual; empty (lo > hi) for endless planes.
  Box3 Bounds(rs_id visual) const;
  // Points on the outside of a visual, in the world. None for the ground and for endless planes.
  std::vector<Vec3> Outline(rs_id visual) const;

 private:
  struct Item {
    uint32_t visual = 0;  // index in visuals_
    Vec3 size{};
    std::shared_ptr<const TriangleMesh> mesh;
    std::shared_ptr<const Alpha> alpha;  // leaves: only this part of the surface is there
    std::shared_ptr<const Heights> ground;
    bool copy = false;  // one of many, standing at `local` in the visual, turned by `yaw`
    Vec3 local{};
    double yaw = 0;
    Vec3 position{};
    std::array<double, 9> rotation{};  // rows; body to world
    bool endless = false;              // a ground plane, which has no bounds
    Box3 box;                          // in the world
  };
  // What belongs to one visual: items_[first ... first + count).
  struct Group {
    uint32_t first = 0, count = 0;
    rs_pose pose{};
    bool present = false, moves = false;
    uint32_t frame = 0;  // of an actor
  };
  // Bounded shapes that are searched together. Those that never moved are sorted only once.
  struct Set {
    std::vector<uint32_t> items;
    Bvh bvh;
  };
  void Place(Item &item, const rs_pose &pose) const;
  void Collect(Set &set, bool moving) const;
  double CastItem(const Item &item, const Vec3 &origin, const Vec3 &dir, double tmin, double tmax) const;
  std::vector<rs_visual> visuals_;
  std::vector<Item> items_;
  std::vector<Group> groups_;
  Set still_, moving_;
  std::vector<uint32_t> endless_;
};

std::array<double, 9> RotationOf(const double q[4]);
Vec3 Rotate(const std::array<double, 9> &r, const Vec3 &v);

}  // namespace robosim

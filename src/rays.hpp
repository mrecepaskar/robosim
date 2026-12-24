// Ray casting against the drawn shapes of a scene. Exact and independent of any
// renderer, so that a LiDAR gives the same ranges with and without a window.
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>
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
  // `hit` gets the visual, when there is one.
  double Cast(const Vec3 &origin, const Vec3 &dir, double tmin, double tmax, rs_id *hit = nullptr) const;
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

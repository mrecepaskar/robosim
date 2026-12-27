// The physics engine "jolt": Jolt Physics behind the interface of gz-physics.
// Bodies are kept in Jolt; this is what Gazebo knows about them.
#pragma once
#include <Jolt/Jolt.h>
//
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Collision/GroupFilter.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>
#include <Jolt/Physics/Collision/SimShapeFilter.h>
#include <Jolt/Physics/Constraints/TwoBodyConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>

#include <Eigen/Geometry>
#include <gz/common/Mesh.hh>
#include <gz/common/geospatial/HeightmapData.hh>
#include <gz/math/Pose3.hh>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <sdf/Collision.hh>
#include <set>
#include <string>
#include <vector>

namespace robosim::jolt {
using Iso = Eigen::Isometry3d;
using V3 = Eigen::Vector3d;
constexpr double INF = std::numeric_limits<double>::infinity();

inline JPH::Vec3 vec(const V3 &v) { return {float(v.x()), float(v.y()), float(v.z())}; }
inline V3 vec(JPH::Vec3Arg v) { return {v.GetX(), v.GetY(), v.GetZ()}; }
inline JPH::RVec3 rvec(const V3 &v) { return {v.x(), v.y(), v.z()}; }
inline JPH::Quat quat(const Eigen::Quaterniond &q) { return JPH::Quat(float(q.x()), float(q.y()), float(q.z()), float(q.w())).Normalized(); }
inline Eigen::Quaterniond quat(JPH::QuatArg q) { return Eigen::Quaterniond(q.GetW(), q.GetX(), q.GetY(), q.GetZ()).normalized(); }

struct World;
struct Model;
struct Link;
struct Joint;

/// A convex shape, a mesh or a height map: a part of a collision.
struct Leaf {
  JPH::RefConst<JPH::Shape> shape;
  Iso at = Iso::Identity();  ///< in the frame of the collision
};

/// A collision of Gazebo.
struct Shape {
  std::size_t id = 0;
  std::string name;
  Link *link = nullptr;
  Iso pose = Iso::Identity();  ///< in the link
  std::vector<Leaf> leaves;
  Eigen::AlignedBox3d box;     ///< in its own frame
  uint16_t collide = 0xffff;
  std::optional<uint16_t> category;
  float mu = 1, restitution = 0;
};

/// What Jolt moves as one: links that fixed joints hold together.
struct Rigid {
  World *world = nullptr;
  JPH::Body *body = nullptr;
  std::vector<Link *> links;
  std::vector<Joint *> joints;
  bool fixed = false, changed = true;
  V3 com = V3::Zero();                        ///< in its frame, that of its first link
  V3 v0 = V3::Zero(), w0 = V3::Zero();        ///< before the last step
  V3 acc = V3::Zero(), angularAcc = V3::Zero();  ///< of its centre of mass, in the last step

  Iso Pose() const;
  V3 Centre() const;
  V3 LinearVelocity(const V3 &point) const;
  V3 AngularVelocity() const;
  void SetVelocity(const V3 &linear, const V3 &angular);  ///< linear: of its centre
  void Move(const Iso &by);                               ///< by a motion of the world frame
};

struct Link {
  std::size_t id = 0;
  std::string name;
  Model *model = nullptr;
  Rigid *rigid = nullptr;
  Iso inRigid = Iso::Identity();
  std::vector<std::shared_ptr<Shape>> shapes;
  std::map<std::string, std::pair<float, float>> surfaces;  ///< friction and bounce of collisions that Gazebo brings later
  std::optional<gz::math::Pose3d> sent;  ///< the pose Gazebo knows
};

enum class Kind { Fixed, Hinge, Slider, Ball, Universal };

struct Joint {
  /// How one axis moves and what moves it.
  struct Axis {
    V3 axis = V3::UnitZ();  ///< in the joint's frame
    double lower = -INF, upper = INF, effort = INF, slowest = -INF, fastest = INF;
    double damping = 0, friction = 0, stiffness = 0, rest = 0;
    double position = 0, velocity = 0, acceleration = 0;
    double force = 0, applied = 0;         ///< for the next step; what the last one got
    std::optional<double> wanted;          ///< velocity that a motor holds
    struct Mimic {
      std::weak_ptr<Joint> leader;
      std::size_t dof;
      double multiplier, offset, reference;
    };
    std::optional<Mimic> mimic;
  };
  std::size_t id = 0;
  std::string name;
  Kind kind = Kind::Fixed;
  Model *model = nullptr;
  Link *parentLink = nullptr, *childLink = nullptr;  ///< no parent: the world
  Rigid *parent = nullptr, *child = nullptr;
  Iso inParent = Iso::Identity(), inChild = Iso::Identity();  ///< its frame in the links
  std::vector<Axis> axes;
  JPH::Ref<JPH::TwoBodyConstraint> constraint;
  double zero = 0;     ///< position at which Jolt's angle is 0
  double dt = 0.001;   ///< of the last step
  bool attached = false;

  Iso ParentFrame() const;
  Iso ChildFrame() const;
  V3 WorldAxis(std::size_t dof) const;
  void Create();
  void Remove();
  void Before(double dt);
  void After(double dt);
  /// The angle nearest to the last one, or the way.
  double Position(std::size_t dof, double expected) const;
  double Velocity(std::size_t dof) const;
  void SetPosition(std::size_t dof, double value);
  void SetVelocity(std::size_t dof, double value);
  /// What the parent does to the child at the joint's origin, in its frame.
  void Wrench(V3 &force, V3 &torque) const;
  /// The rigids that hang on the child.
  std::vector<Rigid *> Beyond() const;

 private:
  double Ease(std::size_t dof, const V3 &axis) const;
  void Push(std::size_t dof, double force);
};

struct Model {
  std::size_t id = 0;
  std::string name;
  World *world = nullptr;
  Model *parent = nullptr;
  bool isStatic = false, selfCollide = false;
  Iso initial = Iso::Identity();
  Link *canonical = nullptr;
  Iso inCanonical = Iso::Identity();  ///< its frame in that link
  std::vector<std::shared_ptr<Model>> models;
  std::vector<std::shared_ptr<Link>> links;
  std::vector<std::shared_ptr<Joint>> joints;
  std::vector<std::unique_ptr<Rigid>> rigids;  ///< of a model of the world, for all in it

  Model *Top() { return parent ? parent->Top() : this; }
  Link *FindLink(const std::string &name);  ///< also "nested::link"
  template <typename F> void EachModel(F &&f) {
    f(*this);
    for (auto &m : models) m->EachModel(f);
  }
};

struct World {
  explicit World(const std::string &name);
  ~World();
  void SetGravity(const V3 &g);
  void Step(double dt);
  void Flush();  ///< brings the shapes to Jolt
  void AddBody(Rigid &rigid, const Iso &pose, double mass, const Eigen::Matrix3d &inertia, float gravity, Model &top);
  void RemoveBody(Rigid &rigid);
  /// All that joints hold together with a model, without what stands fixed.
  std::vector<Rigid *> Together(Model &model);

  std::size_t id = 0;
  std::string name;
  std::vector<std::shared_ptr<Model>> models;
  std::vector<std::shared_ptr<Joint>> attached;
  V3 gravity{0, 0, -9.8};
  double dt = 0;  ///< of the last step
  std::unique_ptr<JPH::PhysicsSystem> system;
  std::map<std::pair<JPH::uint32, JPH::uint32>, int> apart;  ///< models that an attached joint holds together

 private:
  struct Filters;
  std::unique_ptr<Filters> filters;
  std::unique_ptr<JPH::TempAllocator> memory;
  std::unique_ptr<JPH::JobSystem> jobs;
  int movable = 0, threads = 0;
  bool changed = true, warned = false;
  friend struct Rigid;
};

/// The model that a body belongs to: of the filter's groups.
struct Group {
  static JPH::CollisionGroup::GroupID Of(const Model &top) { return JPH::CollisionGroup::GroupID(top.id); }
};

// shapes.cpp
bool AddGeometry(Shape &shape, const sdf::Geometry &geometry, bool isStatic);
bool AddMesh(Shape &shape, const gz::common::Mesh &mesh, const V3 &scale, bool isStatic);
bool AddHeightmap(Shape &shape, const gz::common::HeightmapData &data, const V3 &size, int subSampling);
}  // namespace robosim::jolt

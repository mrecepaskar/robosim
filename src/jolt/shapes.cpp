// Gazebo's collisions as Jolt's shapes. Jolt's cylinders stand along y, Gazebo's along z.
#include "world.hpp"

#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/HeightFieldShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/PlaneShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>

#include <gz/common/Console.hh>
#include <gz/common/SubMesh.hh>
#include <gz/physics/heightmap/detail/SampleHeightmap.hh>
#include <sdf/Box.hh>
#include <sdf/Capsule.hh>
#include <sdf/Cone.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Ellipsoid.hh>
#include <sdf/Geometry.hh>
#include <sdf/Plane.hh>
#include <sdf/Sphere.hh>

#include "MeshPieces.hh"

namespace robosim::jolt {
namespace {
/// Jolt rounds the edges of its shapes by this; as little as is still quick.
float Round(double smallest) { return float(std::min(0.002, 0.05 * smallest)); }

bool Add(Shape &shape, JPH::ShapeSettings &settings, const Iso &at = Iso::Identity()) {
  settings.SetEmbedded();
  settings.mUserData = reinterpret_cast<JPH::uint64>(&shape);
  const auto made = settings.Create();
  if (made.HasError()) {
    gzerr << "Collision [" << shape.name << "]: " << made.GetError() << std::endl;
    return false;
  }
  shape.leaves.push_back({made.Get(), at});
  const auto box = made.Get()->GetLocalBounds();
  const V3 com = vec(made.Get()->GetCenterOfMass());
  shape.box.extend(Eigen::AlignedBox3d(vec(box.mMin) + com, vec(box.mMax) + com).transformed(at));
  return true;
}

bool AddHull(Shape &shape, const JPH::Array<JPH::Vec3> &points) {
  JPH::ConvexHullShapeSettings hull(points, 0.002f);
  hull.mHullTolerance = 1e-5f;
  return Add(shape, hull);
}
}  // namespace

bool AddGeometry(Shape &shape, const sdf::Geometry &geometry, bool isStatic) {
  const Iso upright(Eigen::AngleAxisd(M_PI / 2, V3::UnitX()));
  if (const auto *box = geometry.BoxShape()) {
    const V3 half(box->Size().X() / 2, box->Size().Y() / 2, box->Size().Z() / 2);
    JPH::BoxShapeSettings s(vec(half), Round(half.minCoeff()));
    return Add(shape, s);
  }
  if (const auto *sphere = geometry.SphereShape()) {
    JPH::SphereShapeSettings s(float(sphere->Radius()));
    return Add(shape, s);
  }
  if (const auto *cylinder = geometry.CylinderShape()) {
    const double r = cylinder->Radius(), h = cylinder->Length() / 2;
    JPH::CylinderShapeSettings s(float(h), float(r), Round(std::min(r, h)));
    return Add(shape, s, upright);
  }
  if (const auto *capsule = geometry.CapsuleShape()) {
    if (capsule->Length() <= 0) {
      JPH::SphereShapeSettings s(float(capsule->Radius()));
      return Add(shape, s);
    }
    JPH::CapsuleShapeSettings s(float(capsule->Length() / 2), float(capsule->Radius()));
    return Add(shape, s, upright);
  }
  if (const auto *cone = geometry.ConeShape()) {
    JPH::Array<JPH::Vec3> points{JPH::Vec3(0, 0, float(cone->Length() / 2))};
    for (int i = 0; i < 64; ++i)
      points.push_back(vec(V3(cone->Radius() * cos(i * M_PI / 32), cone->Radius() * sin(i * M_PI / 32), -cone->Length() / 2)));
    return AddHull(shape, points);
  }
  if (const auto *ellipsoid = geometry.EllipsoidShape()) {
    const auto &r = ellipsoid->Radii();
    JPH::Array<JPH::Vec3> points;  // evenly spread, by the golden angle
    for (int i = 0; i < 200; ++i) {
      const double z = 1 - 2 * (i + 0.5) / 200, a = i * 2.399963229728653, s = sqrt(1 - z * z);
      points.push_back(vec(V3(r.X() * s * cos(a), r.Y() * s * sin(a), r.Z() * z)));
    }
    return AddHull(shape, points);
  }
  if (const auto *plane = geometry.PlaneShape()) {
    if (!isStatic) {
      gzerr << "Collision [" << shape.name << "]: a plane cannot move with jolt; left out." << std::endl;
      return false;
    }
    const auto n = plane->Normal().Normalized();
    JPH::PlaneShapeSettings s(JPH::Plane(vec(V3(n.X(), n.Y(), n.Z())), 0), nullptr, 5000);
    return Add(shape, s);
  }
  return false;  // meshes and height maps: Gazebo reads the files and brings them
}

bool AddMesh(Shape &shape, const gz::common::Mesh &mesh, const V3 &scale, bool isStatic) {
  if (!isStatic) {  // Jolt's meshes only stand still
    const std::string name = mesh.Name() + "@" + std::to_string(scale.x()) + "," + std::to_string(scale.y()) + "," + std::to_string(scale.z());
    for (const auto &piece : gz::physics::mujoco::ConvexPieces(name, mesh, {scale.x(), scale.y(), scale.z()})) {
      JPH::Array<JPH::Vec3> points;
      for (std::size_t i = 0; i + 2 < piece.vertices.size(); i += 3)
        points.push_back({piece.vertices[i], piece.vertices[i + 1], piece.vertices[i + 2]});
      AddHull(shape, points);
    }
    return !shape.leaves.empty();
  }
  JPH::VertexList points;
  JPH::IndexedTriangleList faces;
  const bool mirrored = scale.prod() < 0;
  for (unsigned i = 0; i < mesh.SubMeshCount(); ++i) {
    const auto sub = mesh.SubMeshByIndex(i).lock();
    if (!sub || sub->SubMeshPrimitiveType() != gz::common::SubMesh::TRIANGLES) continue;
    const auto first = JPH::uint32(points.size());
    for (unsigned j = 0; j < sub->VertexCount(); ++j) {
      const auto p = sub->Vertex(j);
      points.push_back({float(p.X() * scale.x()), float(p.Y() * scale.y()), float(p.Z() * scale.z())});
    }
    for (unsigned j = 0; j + 2 < sub->IndexCount(); j += 3) {
      const auto a = JPH::uint32(sub->Index(j)), b = JPH::uint32(sub->Index(j + 1)), c = JPH::uint32(sub->Index(j + 2));
      faces.push_back(JPH::IndexedTriangle(first + a, first + (mirrored ? c : b), first + (mirrored ? b : c), 0));
    }
  }
  JPH::MeshShapeSettings s(std::move(points), std::move(faces));
  return Add(shape, s);
}

bool AddHeightmap(Shape &shape, const gz::common::HeightmapData &data, const V3 &size, int subSampling) {
  const auto ground = gz::physics::heightmap::detail::SampleHeightmap(data, size, subSampling, false);
  if (!ground) return false;
  // The other engines space the samples size / count apart, so the ground is one of these spaces smaller than the size says; the same here.
  const unsigned n = ground->vertSize;
  const float dx = float(size.x() / n), dy = float(size.y() / n), half = (n - 1) / 2.f;
  JPH::HeightFieldShapeSettings s(ground->heights.data(), JPH::Vec3(-half * dx, 0, -half * dy), JPH::Vec3(dx, 1, dy), n);
  return Add(shape, s, Iso(Eigen::AngleAxisd(M_PI / 2, V3::UnitX())));
}
}  // namespace robosim::jolt

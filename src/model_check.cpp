#include "model_check.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>

#include <gz/common/Mesh.hh>
#include <gz/common/MeshManager.hh>
#include <gz/common/SubMesh.hh>
#include <gz/common/Util.hh>
#include <gz/sim/Util.hh>
#include <sdf/Box.hh>
#include <sdf/Capsule.hh>
#include <sdf/Collision.hh>
#include <sdf/Cone.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Ellipsoid.hh>
#include <sdf/Geometry.hh>
#include <sdf/Heightmap.hh>
#include <sdf/Joint.hh>
#include <sdf/JointAxis.hh>
#include <sdf/Link.hh>
#include <sdf/Mesh.hh>
#include <sdf/Plane.hh>
#include <sdf/Polyline.hh>
#include <sdf/Sphere.hh>
#include <sdf/Visual.hh>

#include "mesh.hpp"

namespace robosim {
namespace {
constexpr double kSmallest = 1e-6, kLargest = 1e6;  // metres

[[noreturn]] void Refuse(const std::string &part, const std::string &why) { throw std::runtime_error(part + ": " + why); }

void Size(const std::string &part, const char *what, double value) {
  if (value >= kSmallest && value <= kLargest) return;
  std::ostringstream out;
  out << "the " << what << " is " << value << "; it has to be between " << kSmallest << " and " << kLargest;
  Refuse(part, out.str());
}
void Size(const std::string &part, const char *what, const gz::math::Vector3d &value) {
  for (int k = 0; k < 3; ++k) Size(part, what, value[k]);
}
void Place(const std::string &part, const gz::math::Pose3d &pose) {
  if (!pose.IsFinite() || pose.Pos().Abs().Max() > kLargest) Refuse(part, "its place is not a number, or too far away");
}

void CheckMesh(const std::string &part, const sdf::Mesh &shape) {
  for (int k = 0; k < 3; ++k) Size(part, "scale of the mesh, which cannot mirror it here,", shape.Scale()[k]);
  const std::string uri = gz::sim::asFullPath(shape.Uri(), shape.FilePath());
  if (gz::common::findFile(uri).empty()) return;  // a missing file leaves out the shape
  std::lock_guard lock(MeshMutex());
  const auto *mesh = gz::common::MeshManager::Instance()->Load(uri);
  double area = 0;
  for (unsigned s = 0; mesh && s < mesh->SubMeshCount(); ++s) {
    const auto from = mesh->SubMeshByIndex(s).lock();
    if (!from || from->SubMeshPrimitiveType() != gz::common::SubMesh::TRIANGLES) continue;
    if (!shape.Submesh().empty() && from->Name() != shape.Submesh()) continue;
    const auto points = static_cast<int>(from->VertexCount());
    for (int p = 0; p < points; ++p)
      if (const auto at = from->Vertex(p) * shape.Scale(); !at.IsFinite() || at.Abs().Max() > kLargest) Refuse(part, "a point of " + shape.Uri() + " is not a number, or too far away");
    for (unsigned i = 0; i + 2 < from->IndexCount(); i += 3) {
      const int a = from->Index(i), b = from->Index(i + 1), c = from->Index(i + 2);
      if (std::min({a, b, c}) < 0 || std::max({a, b, c}) >= points) Refuse(part, "a triangle of " + shape.Uri() + " has a point that is not there");
      area += (from->Vertex(b) - from->Vertex(a)).Cross(from->Vertex(c) - from->Vertex(a)).Length() / 2;
    }
  }
  if (!(area > 0)) Refuse(part, "there are no triangles in " + shape.Uri() + (shape.Submesh().empty() ? "" : ", submesh " + shape.Submesh()));
}

void CheckGeometry(const std::string &part, const sdf::Geometry &g, bool touches) {
  if (const auto *s = g.BoxShape()) Size(part, "size of the box", s->Size());
  if (const auto *s = g.SphereShape()) Size(part, "radius", s->Radius());
  if (const auto *s = g.CylinderShape()) Size(part, "radius", s->Radius()), Size(part, "length", s->Length());
  if (const auto *s = g.CapsuleShape()) Size(part, "radius", s->Radius()), Size(part, "length", s->Length());
  if (const auto *s = g.ConeShape()) Size(part, "radius", s->Radius()), Size(part, "length", s->Length());
  if (const auto *s = g.EllipsoidShape()) Size(part, "radius", s->Radii());
  if (const auto *s = g.PlaneShape(); s && !(s->Normal().IsFinite() && std::abs(s->Normal().Length() - 1) < 1e-3)) Refuse(part, "the normal of the plane has no direction");
  if (const auto *s = g.HeightmapShape()) Size(part, "size of the heightmap", s->Size());
  for (const auto &s : g.PolylineShape()) {
    Size(part, "height", s.Height());
    for (uint64_t p = 0; p < s.PointCount(); ++p)
      if (const auto *at = s.PointByIndex(p); !at->IsFinite() || std::max(std::abs(at->X()), std::abs(at->Y())) > kLargest) Refuse(part, "a point is not a number, or too far away");
  }
  if (const auto *s = g.MeshShape(); s && touches) CheckMesh(part, *s);
}

void CheckMass(const std::string &part, const gz::math::Inertiald &inertia) {
  const auto &m = inertia.MassMatrix();
  const auto moments = m.PrincipalMoments();
  if (!(m.Mass() >= 1e-9 && m.Mass() <= 1e12)) Refuse(part, "the mass has to be between 1e-9 and 1e12 kg");
  // As if all of it were within 10 micrometres of an axis: the first touch would turn it endlessly fast.
  if (!moments.IsFinite() || !(moments.Min() >= m.Mass() * 1e-10) || moments.Max() > 1e18) Refuse(part, "the moments of inertia are too small for the mass, too large or not numbers");
  Place(part + ", inertial", inertia.Pose());
}
}  // namespace

void CheckModel(const sdf::Model &model, bool shapes) {
  for (uint64_t i = 0; i < model.ModelCount(); ++i) CheckModel(*model.ModelByIndex(i), shapes);
  if (shapes) Place("model " + model.Name(), model.RawPose());
  for (uint64_t i = 0; i < model.LinkCount(); ++i) {
    const sdf::Link &link = *model.LinkByIndex(i);
    const std::string part = "link " + link.Name();
    if (!shapes) {
      if (!model.Static()) CheckMass(part, link.Inertial());
      continue;
    }
    Place(part, link.RawPose());
    for (uint64_t k = 0; k < link.CollisionCount(); ++k) {
      const auto &one = *link.CollisionByIndex(k);
      Place(part + ", collision " + one.Name(), one.RawPose()), CheckGeometry(part + ", collision " + one.Name(), *one.Geom(), true);
    }
    for (uint64_t k = 0; k < link.VisualCount(); ++k) {
      const auto &one = *link.VisualByIndex(k);
      Place(part + ", visual " + one.Name(), one.RawPose()), CheckGeometry(part + ", visual " + one.Name(), *one.Geom(), false);
    }
  }
  for (uint64_t i = 0; shapes && i < model.JointCount(); ++i) {
    const sdf::Joint &joint = *model.JointByIndex(i);
    const std::string part = "joint " + joint.Name();
    Place(part, joint.RawPose());
    for (unsigned k = 0; k < 2; ++k)
      if (const auto *axis = joint.Axis(k)) {
        if (!axis->Xyz().IsFinite() || !(axis->Xyz().Length() > 1e-6)) Refuse(part, "the axis has no direction");
        for (const double v : {axis->Lower(), axis->Upper(), axis->Effort(), axis->MaxVelocity(), axis->Damping(), axis->Friction(), axis->SpringStiffness()})
          if (std::isnan(v)) Refuse(part, "a limit of the axis is not a number");
        if (axis->Lower() > axis->Upper()) Refuse(part, "the lower limit of the axis is above the upper one");
      }
  }
}

}  // namespace robosim

// Works out the normals of shapes for collisions whose file has none, before the physics system reads them.
//
// Its dartsim side leaves out such shapes, and when none is left ODE ends the program. Files without normals are common:
// CAD programs and scripts write them. Normals do not matter for contacts, only that they are there.
#pragma once

#include <algorithm>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

#include <gz/common/Mesh.hh>
#include <gz/common/MeshManager.hh>
#include <gz/common/SubMesh.hh>
#include <gz/common/Util.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Geometry.hh>
#include <sdf/Mesh.hh>

#include "mesh.hpp"

namespace robosim {

class BareMeshes : public gz::sim::System,
                   public gz::sim::ISystemConfigurePriority,
                   public gz::sim::ISystemReset,
                   public gz::sim::ISystemPreUpdate {
 public:
  void Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &) override {}  // without it gz-sim drops the system

  // After those who bring new models, and all of PreUpdate comes before the physics.
  PriorityType ConfigurePriority() override { return std::numeric_limits<PriorityType>::max(); }

  void PreUpdate(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &ecm) override {
    ecm.EachNew<gz::sim::components::Collision, gz::sim::components::Geometry>(
        [](const gz::sim::Entity &, const gz::sim::components::Collision *, const gz::sim::components::Geometry *geometry) {
          if (const auto *mesh = geometry->Data().MeshShape()) Dress(gz::sim::asFullPath(mesh->Uri(), mesh->FilePath()));
          return true;
        });
  }

 private:
  static void Dress(const std::string &uri) {
    if (gz::common::findFile(uri).empty()) return;
    std::lock_guard lock(MeshMutex());
    const auto *mesh = gz::common::MeshManager::Instance()->Load(uri);  // kept under this very name, under which the physics asks for it
    for (unsigned s = 0; mesh && s < mesh->SubMeshCount(); ++s) {
      const auto part = mesh->SubMeshByIndex(s).lock();
      if (!part || part->SubMeshPrimitiveType() != gz::common::SubMesh::TRIANGLES || part->NormalCount() >= part->VertexCount()) continue;
      const unsigned points = part->VertexCount();
      std::vector<gz::math::Vector3d> normals(points);
      for (unsigned i = 0; i + 2 < part->IndexCount(); i += 3) {
        const int a = part->Index(i), b = part->Index(i + 1), c = part->Index(i + 2);
        if (std::min({a, b, c}) < 0 || std::max({a, b, c}) >= static_cast<int>(points)) continue;
        const auto normal = (part->Vertex(b) - part->Vertex(a)).Cross(part->Vertex(c) - part->Vertex(a));
        for (const int p : {a, b, c}) normals[p] += normal;
      }
      for (unsigned p = 0; p < points; ++p) {
        const auto normal = normals[p].SquaredLength() > 0 ? normals[p].Normalized() : gz::math::Vector3d::UnitZ;
        if (p < part->NormalCount()) part->SetNormal(p, normal);
        else part->AddNormal(normal);
      }
    }
  }
};

}  // namespace robosim

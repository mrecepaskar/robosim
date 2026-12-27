// robosim: MuJoCo collides the convex hull of a mesh. This cuts a mesh into
// convex pieces, so that a hall is hollow and a wood has gaps between trees,
// as with Gazebo's other engines.
#ifndef GZ_PHYSICS_MUJOCO_MESHPIECES_HH_
#define GZ_PHYSICS_MUJOCO_MESHPIECES_HH_

#include <string>
#include <vector>

#include <gz/common/Mesh.hh>
#include <gz/math/Vector3.hh>

namespace gz::physics::mujoco
{
struct MeshPiece
{
  std::vector<float> vertices;
  std::vector<int> faces;
};

/// \brief The pieces of _mesh, scaled. Kept for the life of the process.
/// - A part that is connected, closed and convex is a piece.
/// - Of any other part each triangle is a piece, with some thickness behind
///   its front: things stand on its true surface, on the side it looks to.
/// \param[in] _name A name that is another one for another mesh or scale
const std::vector<MeshPiece> &ConvexPieces(const std::string &_name,
                                           const common::Mesh &_mesh,
                                           const math::Vector3d &_scale);
}

#endif

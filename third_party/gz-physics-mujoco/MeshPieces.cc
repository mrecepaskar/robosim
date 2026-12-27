#include "MeshPieces.hh"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <map>
#include <mutex>
#include <numeric>
#include <unordered_map>
#include <utility>

#include <gz/common/Console.hh>
#include <gz/common/SubMesh.hh>

namespace gz::physics::mujoco
{
namespace
{
using V = math::Vector3d;
using Face = std::array<int, 3>;

/// A part of more triangles than this is not taken triangle by triangle.
constexpr std::size_t kMostTriangles = 20000;
struct Part
{
  std::vector<V> points;
  std::vector<Face> faces;
};

/////////////////////////////////////////////////
V Normal(const Part &_part, const Face &_face)
{
  const V &a = _part.points[_face[0]];
  return (_part.points[_face[1]] - a).Cross(_part.points[_face[2]] - a);
}

/////////////////////////////////////////////////
/// \brief The connected parts of a mesh. Corners at the same place are one.
std::vector<Part> Parts(const common::Mesh &_mesh, const V &_scale)
{
  std::map<std::array<double, 3>, int> known;
  std::vector<V> points;
  std::vector<Face> faces;
  const bool mirrored = _scale.X() * _scale.Y() * _scale.Z() < 0;
  for (unsigned int s = 0; s < _mesh.SubMeshCount(); ++s)
  {
    const auto sub = _mesh.SubMeshByIndex(s).lock();
    if (!sub || sub->SubMeshPrimitiveType() != common::SubMesh::TRIANGLES)
      continue;
    std::vector<int> of(sub->VertexCount());
    for (unsigned int i = 0; i < sub->VertexCount(); ++i)
    {
      const V p = sub->Vertex(i) * _scale;
      const auto [at, isNew] =
          known.try_emplace({p.X(), p.Y(), p.Z()}, points.size());
      if (isNew)
        points.push_back(p);
      of[i] = at->second;
    }
    for (unsigned int i = 0; i + 2 < sub->IndexCount(); i += 3)
    {
      Face f{of.at(sub->Index(i)), of.at(sub->Index(i + 1)),
             of.at(sub->Index(i + 2))};
      if (f[0] == f[1] || f[1] == f[2] || f[0] == f[2])
        continue;
      if (mirrored)
        std::swap(f[1], f[2]);
      faces.push_back(f);
    }
  }

  std::vector<int> root(points.size());
  std::iota(root.begin(), root.end(), 0);
  auto find = [&](int _i)
  {
    while (root[_i] != _i)
      _i = root[_i] = root[root[_i]];
    return _i;
  };
  for (const Face &f : faces)
  {
    root[find(f[1])] = find(f[0]);
    root[find(f[2])] = find(f[0]);
  }

  std::vector<Part> parts;
  std::unordered_map<int, std::size_t> partOf;
  std::vector<int> index(points.size(), -1);
  for (const Face &f : faces)
  {
    const auto [at, isNew] = partOf.try_emplace(find(f[0]), parts.size());
    if (isNew)
      parts.emplace_back();
    Part &part = parts[at->second];
    Face own;
    for (int i = 0; i < 3; ++i)
    {
      if (index[f[i]] < 0)
      {
        index[f[i]] = static_cast<int>(part.points.size());
        part.points.push_back(points[f[i]]);
      }
      own[i] = index[f[i]];
    }
    part.faces.push_back(own);
  }
  return parts;
}

/////////////////////////////////////////////////
/// \brief If each edge has a face on both sides.
bool IsClosed(const Part &_part)
{
  std::map<std::pair<int, int>, int> uses;
  for (const Face &f : _part.faces)
  {
    for (int i = 0; i < 3; ++i)
      ++uses[std::minmax(f[i], f[(i + 1) % 3])];
  }
  return std::all_of(uses.begin(), uses.end(),
                     [](const auto &_use) { return _use.second % 2 == 0; });
}

/////////////////////////////////////////////////
/// \brief Below 0 if its faces look inside, as those of a room do.
double Volume(const Part &_part)
{
  double sum = 0;
  for (const Face &f : _part.faces)
  {
    sum += (_part.points[f[0]] - _part.points[0]).Dot(
        (_part.points[f[1]] - _part.points[0]).Cross(
            _part.points[f[2]] - _part.points[0]));
  }
  return sum / 6;
}

/////////////////////////////////////////////////
/// \brief If all of it lies on one side of each of its faces, but for 1 % of
/// its size.
bool IsConvex(const Part &_part)
{
  V low = _part.points.front(), high = low;
  for (const V &p : _part.points)
  {
    low.Min(p);
    high.Max(p);
  }
  const double most = 0.01 * (high - low).Length();
  for (const Face &f : _part.faces)
  {
    const V normal = Normal(_part, f).Normalized();
    const double at = normal.Dot(_part.points[f[0]]);
    bool front = false, back = false;
    for (const V &p : _part.points)
    {
      const double d = normal.Dot(p) - at;
      front = front || d > most;
      back = back || d < -most;
      if (front && back)
        return false;
    }
  }
  return true;
}

/////////////////////////////////////////////////
MeshPiece Whole(const Part &_part)
{
  MeshPiece piece;
  for (const V &p : _part.points)
  {
    for (int i = 0; i < 3; ++i)
      piece.vertices.push_back(static_cast<float>(p[i]));
  }
  for (const Face &f : _part.faces)
    piece.faces.insert(piece.faces.end(), f.begin(), f.end());
  return piece;
}

/////////////////////////////////////////////////
/// \brief How far it is from a point along a direction to a face of the part.
double Distance(const Part &_part, const V &_from, const V &_way, double _most)
{
  for (const Face &f : _part.faces)
  {
    const V &a = _part.points[f[0]];
    const V ab = _part.points[f[1]] - a, ac = _part.points[f[2]] - a;
    const V p = _way.Cross(ac);
    const double det = ab.Dot(p);
    if (std::abs(det) < 1e-12)
      continue;
    const V t = _from - a, q = t.Cross(ab);
    const double d = ac.Dot(q) / det;
    if (d < 1e-6 || d >= _most)
      continue;
    const double u = t.Dot(p) / det, v = _way.Dot(q) / det;
    if (u >= 0 && v >= 0 && u + v <= 1)
      _most = d;
  }
  return _most;
}

/////////////////////////////////////////////////
/// \brief Each triangle, with a thickness behind it that does not reach
/// through a thin wall.
void AddTriangles(const Part &_part, std::vector<MeshPiece> &_pieces)
{
  for (const Face &f : _part.faces)
  {
    V normal = Normal(_part, f);
    const double twiceArea = normal.Length();
    if (twiceArea < 1e-10)
      continue;
    normal /= twiceArea;
    const V &a = _part.points[f[0]], &b = _part.points[f[1]],
            &c = _part.points[f[2]];
    const V middle = (a + b + c) / 3.0;
    double thick = 0.1;
    if (_part.faces.size() <= 4000)
    {
      for (const V &corner : {a, b, c})
      {
        thick = std::min(thick, Distance(
            _part, corner * 0.8 + middle * 0.2, -normal, 2 * thick) / 2);
      }
    }
    thick = std::min(thick, Distance(_part, middle, -normal, 2 * thick) / 2);
    const V back = normal * -std::max(thick, 0.0005);
    Part wedge;
    wedge.points = {a, b, c, a + back, b + back, c + back};
    wedge.faces = {{0, 1, 2}, {3, 5, 4}, {0, 3, 4}, {0, 4, 1},
                   {1, 4, 5}, {1, 5, 2}, {2, 5, 3}, {2, 3, 0}};
    _pieces.push_back(Whole(wedge));
  }
}
}  // namespace

/////////////////////////////////////////////////
const std::vector<MeshPiece> &ConvexPieces(const std::string &_name,
                                           const common::Mesh &_mesh,
                                           const math::Vector3d &_scale)
{
  static std::mutex mutex;
  static std::map<std::string, std::vector<MeshPiece>> known;
  const std::lock_guard<std::mutex> lock(mutex);
  const auto [at, isNew] = known.try_emplace(_name);
  auto &pieces = at->second;
  if (!isNew)
    return pieces;

  for (const Part &part : Parts(_mesh, _scale))
  {
    if (IsClosed(part) && Volume(part) > 0 && IsConvex(part))
    {
      pieces.push_back(Whole(part));
    }
    else if (part.faces.size() <= kMostTriangles)
    {
      AddTriangles(part, pieces);
    }
    else
    {
      gzwarn << "Mesh [" << _name << "] is not convex and has a part of "
             << part.faces.size() << " triangles. More than " << kMostTriangles
             << " are too many for MuJoCo, which takes its convex hull: use a "
             << "heightmap, a simpler mesh or another physics engine."
             << std::endl;
      pieces.push_back(Whole(part));
    }
  }
  return pieces;
}
}  // namespace gz::physics::mujoco

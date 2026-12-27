#include "Heightfield.hh"

#include <algorithm>
#include <array>
#include <cmath>

#include <mujoco/mujoco.h>

namespace gz::physics::mujoco
{
namespace
{
mjfCollision originals[mjNGEOMTYPES];

/////////////////////////////////////////////////
/// \brief A contact where a point of a body is in the ground.
/// \param[in] _p The point in the world
/// \return If there is one
bool Touches(const mjModel *_m, const mjData *_d, int _field, const mjtNum *_p,
             mjtNum _margin, mjPreContact &_contact)
{
  const int id = _m->geom_dataid[_field];
  const int rows = _m->hfield_nrow[id], columns = _m->hfield_ncol[id];
  const mjtNum *size = _m->hfield_size + 4 * id;
  const float *data = _m->hfield_data + _m->hfield_adr[id];
  const mjtNum *axes = _d->geom_xmat + 9 * _field;

  mjtNum p[3], offset[3];
  mju_sub3(offset, _p, _d->geom_xpos + 3 * _field);
  mju_mulMatTVec3(p, axes, offset);
  const mjtNum dx = 2 * size[0] / (columns - 1), dy = 2 * size[1] / (rows - 1);
  const mjtNum x = (p[0] + size[0]) / dx, y = (p[1] + size[1]) / dy;
  if (!(x >= 0 && y >= 0 && x <= columns - 1 && y <= rows - 1) ||
      p[2] < -size[3])
  {
    return false;
  }
  const int c = std::min(static_cast<int>(x), columns - 2);
  const int r = std::min(static_cast<int>(y), rows - 2);
  const auto height = [&](int _r, int _c)
  { return static_cast<mjtNum>(data[_r * columns + _c]) * size[2]; };

  // MuJoCo cuts each cell from the corner (r, c) to (r + 1, c + 1).
  const mjtNum u = x - c, v = y - r, h = height(r, c), far = height(r + 1, c + 1);
  mjtNum alongX, alongY;
  if (v > u)
  {
    alongY = height(r + 1, c) - h;
    alongX = far - height(r + 1, c);
  }
  else
  {
    alongX = height(r, c + 1) - h;
    alongY = far - height(r, c + 1);
  }
  mjtNum normal[3] = {-alongX / dx, -alongY / dy, 1};
  const mjtNum above = p[2] - (h + u * alongX + v * alongY);
  const mjtNum dist = above / mju_normalize3(normal);
  if (dist >= _margin)
    return false;

  _contact.dist = dist;
  mju_mulMatVec3(_contact.normal, axes, normal);
  mju_zero(_contact.tangent, 3);
  mju_addScl3(_contact.pos, _p, _contact.normal, -dist / 2);
  return true;
}

/////////////////////////////////////////////////
/// \brief The points that a body can stand on.
int Corners(const mjModel *_m, const mjData *_d, int _field, int _geom,
            std::array<std::array<mjtNum, 3>, 8> &_points)
{
  const mjtNum *at = _d->geom_xpos + 3 * _geom;
  const mjtNum *axes = _d->geom_xmat + 9 * _geom;
  const mjtNum *size = _m->geom_size + 3 * _geom;
  int n = 0;
  const auto add = [&](mjtNum _x, mjtNum _y, mjtNum _z)
  {
    const mjtNum p[3] = {_x, _y, _z};
    mju_mulMatVec3(_points[n].data(), axes, p);
    mju_addTo3(_points[n++].data(), at);
  };
  if (_m->geom_type[_geom] == mjGEOM_BOX)
  {
    for (int i = 0; i < 8; ++i)
    {
      add(i & 1 ? size[0] : -size[0], i & 2 ? size[1] : -size[1],
          i & 4 ? size[2] : -size[2]);
    }
    return n;
  }

  // Of each end of a cylinder the lowest point of the rim, and three more if
  // it stands upright, where all of the rim is about as low.
  const mjtNum *field = _d->geom_xmat + 9 * _field;
  const mjtNum down[3] = {-field[2], -field[5], -field[8]};
  mjtNum way[3];
  mju_mulMatTVec3(way, axes, down);
  const bool upright = std::abs(way[2]) > 0.7;
  mjtNum length = std::hypot(way[0], way[1]);
  if (length < 1e-9)
    way[0] = 1, way[1] = 0, length = 1;
  const mjtNum a = way[0] / length * size[0], b = way[1] / length * size[0];
  for (const mjtNum z : {size[1], -size[1]})
  {
    add(a, b, z);
    if (upright)
      add(-b, a, z), add(-a, -b, z), add(b, -a, z);
  }
  return n;
}

/////////////////////////////////////////////////
int Collide(const mjModel *_m, mjData *_d, mjPreContact *_contacts, int _field,
            int _geom, mjtNum _margin)
{
  const auto original = originals[_m->geom_type[_geom]];
  std::array<std::array<mjtNum, 3>, 8> points;
  const int corners = Corners(_m, _d, _field, _geom, points);
  int n = 0;
  mjPreContact found[8];
  for (int i = 0; i < corners; ++i)
    n += Touches(_m, _d, _field, points[i].data(), _margin, found[n]);
  if (n >= 3)
  {
    std::copy(found, found + n, _contacts);
    return n;
  }

  // On two corners or fewer it may also lie on a ridge between them.
  int all = original(_m, _d, _contacts, _field, _geom, _margin);
  const int ridges = all;
  for (int i = 0; i < n && all < mjMAXCONPAIR; ++i)
  {
    const bool known = std::any_of(_contacts, _contacts + ridges, [&](auto &_c)
    { return mju_dist3(_c.pos, found[i].pos) < 1e-3; });
    if (!known)
      _contacts[all++] = found[i];
  }
  return all;
}
}  // namespace

/////////////////////////////////////////////////
void UseCornersOnHeightfields()
{
  static const bool once = []()
  {
    for (const int type : {mjGEOM_BOX, mjGEOM_CYLINDER})
    {
      originals[type] = mjCOLLISIONFUNC[mjGEOM_HFIELD][type];
      mjCOLLISIONFUNC[mjGEOM_HFIELD][type] = Collide;
    }
    return true;
  }();
  static_cast<void>(once);
}
}  // namespace gz::physics::mujoco

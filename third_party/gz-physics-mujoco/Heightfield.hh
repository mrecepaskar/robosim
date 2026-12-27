#ifndef GZ_PHYSICS_MUJOCO_HEIGHTFIELD_HH_
#define GZ_PHYSICS_MUJOCO_HEIGHTFIELD_HH_

namespace gz::physics::mujoco
{
/// \brief robosim: let boxes and cylinders stand on a height field with their
/// corners. MuJoCo makes one contact for each triangle of the ground, so what
/// is smaller than a triangle stood on one point and rocked for ever.
/// Affects all of the process; more than one call does no harm.
void UseCornersOnHeightfields();
}

#endif

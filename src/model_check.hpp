#pragma once
#include <sdf/Model.hh>

namespace robosim {
/// The physics engine ends the program over a box without a size or a mesh without triangles. Throws std::runtime_error, which says what is wrong
/// with which part, for a model that it would not bear. `shapes`: sizes, places and joints; otherwise masses, which may have to be worked out from sound shapes.
void CheckModel(const sdf::Model &model, bool shapes);
}  // namespace robosim

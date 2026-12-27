// Rooms: walls along drawn lines, with doors and windows in them, as the text of a model.
#pragma once

#include <string>

namespace robosim {
/// `words`: points="0,0 4,0 4,3" in metres, closed=yes, name=, height=2.6, thickness=0.15, color=0.86,0.84,0.8, z= (of the ground),
/// openings="WALL:AT:WIDTH:SILL:TOP ...": in which wall (from 0), how far its middle is from the start of the wall. With a sill it is a window with glass.
/// The model stands at its own first point; the words are kept in it. Throws std::runtime_error.
std::string WallsSdf(const std::string &words);
/// The words that the walls in this text were made of; empty when it holds none.
std::string WallsWords(const std::string &sdf);
}  // namespace robosim

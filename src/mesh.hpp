#pragma once

#include <mutex>

namespace robosim {
// gz-common's mesh manager keeps every file it has read and is not safe to call in parallel.
std::mutex &MeshMutex();
}  // namespace robosim

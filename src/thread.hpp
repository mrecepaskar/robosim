#pragma once
#include <locale.h>

namespace robosim {
// A host may load the core into its own link namespace (dlmopen). The core then
// has its own C library, whose per-thread character tables are empty on threads
// that the host made, and isspace() and friends crash. Setting the locale fills
// them. Called on entry by every function that does more than copy a snapshot.
inline void PrepareThread() {
  static thread_local bool ready = false;
  if (ready) return;
  uselocale(uselocale(static_cast<locale_t>(nullptr)));
  ready = true;
}
}  // namespace robosim

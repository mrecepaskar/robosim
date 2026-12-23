#include <algorithm>
#include <cstdio>
#include <exception>

#include "backend.hpp"

struct rs_world {
  std::unique_ptr<robosim::Backend> backend;
};

namespace {
template <typename T>
size_t Copy(const std::vector<T> &from, T *out, size_t capacity) {
  if (out) std::copy_n(from.begin(), std::min(capacity, from.size()), out);
  return from.size();
}

void SetError(char *err, size_t size, const char *text) {
  if (err && size) std::snprintf(err, size, "%s", text);
}
}  // namespace

// No exception may cross this boundary.
extern "C" {

uint32_t rs_abi_version(void) { return RS_ABI_VERSION; }

rs_world *rs_open(const rs_config *config, char *err, size_t err_size) {
  if (!config || config->abi_version != RS_ABI_VERSION) {
    SetError(err, err_size, "ABI version mismatch between host and core");
    return nullptr;
  }
  if (!config->world_file) {
    SetError(err, err_size, "world_file is required");
    return nullptr;
  }
  try {
    auto backend = robosim::MakeGzBackend(
        config->world_file, config->server_config ? config->server_config : "");
    return new rs_world{std::move(backend)};
  } catch (const std::exception &e) {
    SetError(err, err_size, e.what());
  } catch (...) {
    SetError(err, err_size, "unknown error");
  }
  return nullptr;
}

void rs_close(rs_world *world) { delete world; }

int rs_step(rs_world *world, uint32_t steps) {
  try {
    world->backend->Step(steps);
    return 0;
  } catch (const std::exception &e) {
    std::fprintf(stderr, "[robosim] step failed: %s\n", e.what());
  } catch (...) {
    std::fprintf(stderr, "[robosim] step failed\n");
  }
  return -1;
}

void rs_set_paused(rs_world *w, int paused) { w->backend->SetPaused(paused != 0); }
int rs_paused(const rs_world *w) { return w->backend->Paused(); }
double rs_requested_rtf(const rs_world *w) { return w->backend->Latest()->requested_rtf; }
const char *rs_world_name(const rs_world *w) { return w->backend->WorldName().c_str(); }
int64_t rs_sim_time_ns(const rs_world *w) { return w->backend->Latest()->sim_time_ns; }
int64_t rs_step_size_ns(const rs_world *w) { return w->backend->StepSizeNs(); }
uint64_t rs_scene_version(const rs_world *w) { return w->backend->Latest()->scene_version; }

size_t rs_entities(const rs_world *w, rs_entity *out, size_t capacity) {
  return Copy(w->backend->Latest()->entities, out, capacity);
}
size_t rs_visuals(const rs_world *w, rs_visual *out, size_t capacity) {
  return Copy(w->backend->Latest()->visuals, out, capacity);
}
size_t rs_poses(const rs_world *w, rs_entity_pose *out, size_t capacity, int64_t *time) {
  const auto s = w->backend->Latest();
  if (time) *time = s->sim_time_ns;
  return Copy(s->poses, out, capacity);
}
}

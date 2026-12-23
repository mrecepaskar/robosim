/* Checks mesh reading: a cube known by hand, then optionally every visual of a
 * real model, given as a third argument such as model://x500. */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "robosim/core.h"

static int failures;
#define CHECK(x) ((x) ? (void)0 : (void)(failures++, printf("FAIL line %d: %s\n", __LINE__, #x)))

/* Volume enclosed by the triangles; positive when they face outwards. */
static double volume(const rs_submesh *s) {
  double sum = 0;
  for (size_t t = 0; t < s->index_count; t += 3) {
    const float *a = s->positions + 3 * s->indices[t], *b = s->positions + 3 * s->indices[t + 1],
                *c = s->positions + 3 * s->indices[t + 2];
    sum += a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) +
           a[2] * (b[0] * c[1] - b[1] * c[0]);
  }
  return sum / 6;
}

static void bounds(const rs_mesh *m, double size[3]) {
  double lo[3] = {INFINITY, INFINITY, INFINITY}, hi[3] = {-INFINITY, -INFINITY, -INFINITY};
  for (size_t i = 0; i < m->submesh_count; i++)
    for (size_t v = 0; v < m->submeshes[i].vertex_count * 3; v++) {
      double x = m->submeshes[i].positions[v];
      lo[v % 3] = fmin(lo[v % 3], x), hi[v % 3] = fmax(hi[v % 3], x);
    }
  for (int k = 0; k < 3; k++) size[k] = hi[k] - lo[k];
}

int main(int argc, char **argv) {
  if (argc < 4) return 2;
  char err[512] = "";
  double size[3];
  const rs_mesh *cube = rs_mesh_load(argv[3], NULL, 0, err, sizeof err);
  if (!cube) return printf("%s\n", err), 1;
  CHECK(cube->submesh_count == 1 && cube->submeshes[0].index_count == 36);
  bounds(cube, size);
  CHECK(size[0] == 2 && size[1] == 4 && size[2] == 6);
  CHECK(fabs(volume(&cube->submeshes[0]) - 48) < 1e-4);
  for (size_t i = 0; i < cube->submeshes[0].vertex_count; i++) {
    const float *n = cube->submeshes[0].normals + 3 * i, *p = cube->submeshes[0].positions + 3 * i;
    CHECK(fabs(n[0] * n[0] + n[1] * n[1] + n[2] * n[2] - 1) < 1e-4);
    CHECK(n[0] * p[0] + n[1] * p[1] + n[2] * p[2] > 0);
  }
  rs_mesh_free(cube);
  err[0] = 0;
  CHECK(!rs_mesh_load("/nope.dae", NULL, 0, err, sizeof err) && err[0]);
  CHECK(!rs_mesh_load(argv[3], "no_such_part", 0, err, sizeof err));

  if (argc > 4) {
    rs_config c = {RS_ABI_VERSION, argv[1], argv[2], NULL};
    rs_world *w = rs_open(&c, err, sizeof err);
    if (!w) return printf("open failed: %s\n", err), 1;
    size_t before = rs_visuals(w, NULL, 0);
    CHECK(rs_spawn(w, argv[4], NULL, NULL, err, sizeof err));
    if (err[0]) printf("%s\n", err);
    static rs_visual v[256];
    size_t n = rs_visuals(w, v, 256), triangles = 0;
    CHECK(n > before && n <= 256);
    for (size_t i = 0; i < n; i++) {
      if (v[i].shape != RS_SHAPE_MESH) continue;
      const rs_mesh *m = rs_mesh_load(v[i].mesh, v[i].submesh, v[i].center_submesh, err, sizeof err);
      CHECK(m);
      if (!m) { printf("  %s\n", err); continue; }
      size_t t = 0;
      for (size_t k = 0; k < m->submesh_count; k++) {
        const rs_submesh *s = &m->submeshes[k];
        t += s->index_count / 3;
        if (s->albedo_map[0] && access(s->albedo_map, R_OK)) printf("  missing texture %s\n", s->albedo_map), failures++;
      }
      if (v[i].albedo_map[0] && access(v[i].albedo_map, R_OK)) printf("  missing texture %s\n", v[i].albedo_map), failures++;
      bounds(m, size);
      printf("%-24s parts=%zu triangles=%zu size=%.3f x %.3f x %.3f m%s\n", strrchr(v[i].mesh, '/') + 1,
             m->submesh_count, t, size[0] * v[i].size[0], size[1] * v[i].size[1],
             size[2] * v[i].size[2], v[i].has_material ? " (SDF material)" : "");
      triangles += t;
      rs_mesh_free(m);
    }
    printf("%zu visuals, %zu triangles\n", n - before, triangles);
    rs_close(w);
  }
  printf(failures ? "%d failure(s)\n" : "all checks passed\n", failures);
  return failures != 0;
}

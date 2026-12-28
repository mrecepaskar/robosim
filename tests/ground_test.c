/* The drawn ground must be the one of the physics; copies of a mesh; holes in leaves. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "robosim/core.h"

#define CHECK(ok) \
  do { if (!(ok)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #ok); exit(1); } } while (0)

static double ray(rs_world *w, double x, double y, double z, double dx, double dy, double dz) {
  const double o[3] = {x, y, z}, d[3] = {dx, dy, dz};
  rs_hit h;
  return rs_raycast(w, o, d, 1000, &h) ? h.distance : INFINITY;
}

int main(int argc, char **argv) {
  CHECK(argc == 3);
  char err[512] = "";
  rs_config c = {RS_ABI_VERSION, argv[1], argv[2], NULL};
  rs_world *w = rs_open(&c, err, sizeof err);
  if (!w) fprintf(stderr, "%s\n", err);
  CHECK(w);
  static rs_visual v[8];
  const size_t n = rs_visuals(w, v, 8);
  CHECK(n == 2);
  const rs_visual *ground = v[0].shape == RS_SHAPE_HEIGHTMAP ? &v[0] : &v[1];
  const rs_heightmap *h = rs_heightmap_load(w, ground->id, err, sizeof err);
  if (!h) fprintf(stderr, "%s\n", err);
  CHECK(h && h->layer_count == 3 && fabs(h->size[0] - 64.0 * 64 / 65) < 1e-9);
  CHECK(h->layers[0].slope == 0 && h->layers[1].min_height == 4 && h->layers[1].fade == 2 && h->layers[2].slope == 35);
  /* What grows where: found next to the world, with its place. */
  CHECK(strstr(h->fields, "ground/leaf.png") && h->fields[0] == '/' && h->field_place[0] == -30 && h->field_place[1] == 28 && h->field_place[2] == 60);
  printf("grid %u x %u\n", h->columns, h->rows);

  /* A vertical ray finds the height of the grid. */
  const uint32_t i = 20, j = 45;
  const double x = h->size[0] * ((double)i / (h->columns - 1) - 0.5), y = h->size[1] * ((double)j / (h->rows - 1) - 0.5);
  CHECK(fabs(100 - ray(w, x, y, 100, 0, 0, -1) - h->heights[j * h->columns + i]) < 1e-5);
  /* A slanted ray ends on the same ground. */
  const double d[3] = {0.5, 0.3, -sqrt(1 - 0.34)}, s = ray(w, -10, -10, 30, d[0], d[1], d[2]);
  const double at[3] = {-10 + s * d[0], -10 + s * d[1], 30 + s * d[2]};
  CHECK(fabs(100 - ray(w, at[0], at[1], 100, 0, 0, -1) - at[2]) < 1e-5);
  rs_heightmap_free(h);

  /* The end of each ball's free fall shows the ground of the physics. */
  static rs_entity e[64];
  static rs_entity_pose p[64];
  const size_t count = rs_entities(w, e, 64);
  double lowest[8], fall[8] = {0}, start[8][2];
  int done[8] = {0}, balls = 0;
  for (int k = 0; k < 8; ++k) lowest[k] = 1e9;
  for (int step = 0; step < 2500 && balls < 8; ++step) {
    CHECK(!rs_step(w, 1));
    const size_t m = rs_poses(w, p, 64, NULL);
    for (size_t a = 0; a < count; ++a)
      if (e[a].kind == RS_MODEL && !strncmp(e[a].name, "ball", 4))
        for (size_t b = 0; b < m; ++b)
          if (p[b].id == e[a].id) {
            const int k = e[a].name[4] - '0';
            if (!step) start[k][0] = p[b].pose.p[0], start[k][1] = p[b].pose.p[1];
            if (done[k]) continue;
            const double v = step ? p[b].pose.p[2] - lowest[k] : 0;
            if (step > 1 && v > fall[k] - 4e-6) done[k] = 1, ++balls; /* free fall adds -9.8e-6 a step */
            else fall[k] = v, lowest[k] = p[b].pose.p[2];
          }
  }
  for (int k = 0; k < 8; ++k) {
    const double seen = 100 - ray(w, start[k][0], start[k][1], 100, 0, 0, -1);
    printf("ball %d: physics %.3f, drawn %.3f, bounced %d\n", k, lowest[k] - 0.05, seen, done[k]);
    CHECK(done[k] && fabs(lowest[k] - 0.05 - seen) < 0.04);
  }

  /* Cards at x = 30 and 36, two metres wide, with a hole for y > 0. */
  CHECK(rs_mesh_instances(argv[1], NULL, 0) == 0);
  for (size_t k = 0; k < n; ++k)
    if (v[k].shape == RS_SHAPE_MESH) {
      rs_mesh_level level[4];
      CHECK(rs_mesh_levels(v[k].mesh, level, 4) == 2 && level[0].distance == 40 && strstr(level[0].mesh, "ground/card.obj"));
      CHECK(level[1].distance == 90 && !level[1].mesh[0]);
    }
  CHECK(rs_mesh_levels(argv[1], NULL, 0) == 0);
  CHECK(fabs(ray(w, 0, -0.5, 21, 1, 0, 0) - 30) < 1e-6);
  CHECK(isinf(ray(w, 0, 0.5, 21, 1, 0, 0)));
  CHECK(fabs(ray(w, 33, -0.5, 21, 1, 0, 0) - 3) < 1e-6);
  /* The third is turned a quarter and twice as large: solid for x > 0. */
  CHECK(fabs(ray(w, 1.5, 0, 23, 0, 1, 0) - 30) < 1e-5);
  CHECK(isinf(ray(w, -1.5, 0, 23, 0, 1, 0)));
  rs_close(w);
  puts("ok");
  return 0;
}

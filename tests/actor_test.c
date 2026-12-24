/* A walking actor: its path, its steps, the bent skin, and rays that hit it as it is now. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "robosim/core.h"

#define CHECK(x) do { if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); exit(1); } } while (0)
#define NEAR(a, b, e) (fabs((double)(a) - (double)(b)) < (e))

/* The point of the skin that stands at (0.1, 0.1, 2), at a frame that bends the joint by `angle`. */
static void check_skin(const char *mesh, unsigned frame, double x, double angle) {
  char name[1100], err[256] = "";
  snprintf(name, sizeof name, "%s:%u", mesh, frame);
  const rs_mesh *m = rs_mesh_load(name, "", 0, err, sizeof err);
  if (!m) printf("%s\n", err);
  CHECK(m && m->submesh_count == 1);
  const double y = 0.1 * cos(angle) - sin(angle), z = 1 + 0.1 * sin(angle) + cos(angle);
  int found = 0;
  const rs_submesh *s = &m->submeshes[0];
  for (size_t i = 0; i < s->vertex_count; i++) {
    const float *p = s->positions + 3 * i, *n = s->normals + 3 * i;
    CHECK(NEAR(n[0] * n[0] + n[1] * n[1] + n[2] * n[2], 1, 1e-4));
    if (NEAR(p[0], x + 0.1, 1e-4) && NEAR(p[1], y, 1e-4) && NEAR(p[2], z, 1e-4)) found = 1;
  }
  CHECK(found);
  rs_mesh_free(m);
}

int main(int argc, char **argv) {
  if (argc != 3) return 2;
  char err[512] = "";
  rs_config c = {RS_ABI_VERSION, argv[1], argv[2], NULL};
  rs_world *w = rs_open(&c, err, sizeof err);
  if (!w) return printf("open failed: %s\n", err), 1;
  static rs_visual v[4];
  rs_entity e[8];
  rs_entity_pose p[8];
  CHECK(rs_visuals(w, v, 4) == 2 && rs_entities(w, e, 8) == 2);
  for (int i = 0; i < 2; i++) CHECK(e[i].kind == RS_ACTOR && v[i].shape == RS_SHAPE_MESH && v[i].frames == 60);
  const int walker = e[0].id == v[0].id && !strcmp(e[0].name, "walker") ? 0 : 1;
  CHECK(!strcmp(e[walker].name, "walker") && v[walker].size[0] == 2 && v[1 - walker].size[0] == 1);
  CHECK(!strcmp(e[1 - walker].name, "stands"));

  /* It waits for a second, then goes 3 m in 6 s; after 2.5 s its steps have made 1.25 m, and the
   * animation, which goes 1 m, is a quarter through its second turn. */
  CHECK(rs_step(w, 350) == 0);
  int64_t time;
  CHECK(rs_poses(w, p, 8, &time) == 2 && time == 3500000000LL);
  const rs_entity_pose *at = p[0].id == v[walker].id ? &p[0] : &p[1], *still = at == p ? &p[1] : &p[0];
  CHECK(NEAR(at->pose.p[0], 10, 1e-6) && at->pose.p[1] > 1 && at->pose.p[1] < 1.3 && NEAR(at->pose.q[3], sqrt(0.5), 1e-6));
  CHECK(at->frame == 38 && still->frame == 15 && NEAR(still->pose.p[0], -10, 1e-9));
  check_skin(v[walker].mesh, 38, 0, 8 / 30.0 * M_PI / 2);          /* the path moves its foot */
  check_skin(v[1 - walker].mesh, 15, 0.5, 15 / 30.0 * M_PI / 2);   /* the animation does */

  /* Its upper half, twice as large, leans to its right hand, which is x here. */
  const double lean = 8 / 30.0 * M_PI / 2;
  const double from[3] = {10 + 2 * 0.9 * sin(lean), -20, 2 + 2 * 0.9 * cos(lean)}, along[3] = {0, 1, 0}, up_there[3] = {10, -20, 3.9};
  rs_hit hit;
  CHECK(rs_raycast(w, from, along, 50, &hit) && hit.visual == v[walker].id && NEAR(hit.point[1], at->pose.p[1] - 0.2, 0.01));
  CHECK(!rs_raycast(w, up_there, along, 50, &hit));
  rs_close(w);
  printf("actor: ok\n");
  return 0;
}

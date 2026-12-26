/* Checks the C interface against a world whose result is known by hand. */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "robosim/core.h"

static int failures;
#define CHECK(x) ((x) ? (void)0 : (void)(failures++, printf("FAIL line %d: %s\n", __LINE__, #x)))

static rs_entity ents[64];
static rs_entity_pose poses[64];

static const rs_pose *find(const rs_world *w, const char *name, int kind) {
  size_t n = rs_entities(w, ents, 64);
  rs_poses(w, poses, 64, NULL);
  for (size_t i = 0; i < n; i++)
    if (ents[i].kind == kind && !strcmp(ents[i].name, name)) return &poses[i].pose;
  return NULL;
}

int main(int argc, char **argv) {
  if (argc != 3) return 2;
  char err[256] = "";
  rs_config bad_abi = {999, argv[1], argv[2], NULL}, bad_file = {RS_ABI_VERSION, "/nope.sdf", argv[2], NULL};
  CHECK(!rs_open(&bad_abi, err, sizeof err) && err[0]);
  err[0] = 0;
  CHECK(!rs_open(&bad_file, err, sizeof err) && err[0]);

  rs_config c = {RS_ABI_VERSION, argv[1], argv[2], NULL};
  rs_world *w = rs_open(&c, err, sizeof err);
  if (!w) return printf("open failed: %s\n", err), 1;

  CHECK(!strcmp(rs_world_name(w), "drop"));
  CHECK(rs_step_size_ns(w) == 1000000);
  CHECK(rs_sim_time_ns(w) == 0);
  CHECK(rs_entities(w, NULL, 0) == 6);
  uint64_t version = rs_scene_version(w);

  rs_visual v[8];
  CHECK(rs_visuals(w, v, 8) == 2);
  int box = v[0].shape == RS_SHAPE_BOX ? 0 : 1;
  CHECK(v[box].shape == RS_SHAPE_BOX && v[box].size[2] == 0.5 && v[box].diffuse[0] == 1.0f);
  CHECK(v[box].cast_shadows && !v[1 - box].cast_shadows);

  CHECK(rs_step(w, 0) == 0 && rs_sim_time_ns(w) == 0);

  /* 0.5 s of free fall: z = 5 - g t^2 / 2 */
  struct timespec a, b;
  clock_gettime(CLOCK_MONOTONIC, &a);
  for (int i = 0; i < 10; i++) {
    CHECK(rs_step(w, 50) == 0);
    /* A ray from above meets the top of the box where it is now. */
    const rs_pose *now = find(w, "box", RS_MODEL);
    const double from[3] = {1, 2, 10}, down[3] = {0, 0, -1};
    rs_hit hit;
    CHECK(now && rs_raycast(w, from, down, 100, &hit) && fabs(hit.point[2] - now->p[2] - 0.5) < 1e-6);
  }
  CHECK(rs_sim_time_ns(w) == 500000000);
  const rs_pose *p = find(w, "box", RS_MODEL);
  CHECK(p && fabs(p->p[2] - (5 - 9.8 * 0.125)) < 0.03 && fabs(p->p[0] - 1) < 1e-6);

  /* 4 s more: at rest on the ground, the visual offset is applied */
  CHECK(rs_step(w, 4000) == 0);
  clock_gettime(CLOCK_MONOTONIC, &b);
  double wall = b.tv_sec - a.tv_sec + (b.tv_nsec - a.tv_nsec) * 1e-9;
  p = find(w, "box", RS_MODEL);
  CHECK(p && fabs(p->p[2] - 0.5) < 0.01);
  for (int i = 0; i < 64; i++)
    if (ents[i].id == v[box].id) CHECK(fabs(poses[i].pose.p[2] - 0.75) < 0.01);
  CHECK(rs_scene_version(w) == version);

  /* paused: updates run, time does not */
  rs_set_paused(w, 1);
  CHECK(rs_step(w, 10) == 0 && rs_paused(w) && rs_sim_time_ns(w) == 4500000000);
  rs_set_paused(w, 0);
  CHECK(rs_step(w, 1) == 0 && !rs_paused(w) && rs_sim_time_ns(w) == 4501000000);
  CHECK(rs_requested_rtf(w) == 1.0);

  /* 4.5 s of simulation must not take 4.5 s: the core never sleeps */
  printf("4.5 s simulated in %.3f s\n", wall);
  CHECK(wall < 2.0);
  rs_close(w);
  printf(failures ? "%d failure(s)\n" : "all checks passed\n", failures);
  return failures != 0;
}

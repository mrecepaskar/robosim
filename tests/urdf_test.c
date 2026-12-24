/* A robot in URDF: from its file and as text, its meshes, joints, copy and saving. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "robosim/core.h"

#define HIGHER 0.1 /* half of its base */
#define CHECK(ok) \
  do { if (!(ok)) { fprintf(stderr, "FAIL line %d: %s (%s)\n", __LINE__, #ok, err); exit(1); } } while (0)

int main(int argc, char **argv) {
  static char err[512], text[200000];
  static rs_visual v[64];
  CHECK(argc == 4);
  rs_config c = {RS_ABI_VERSION, argv[1], argv[2], NULL};
  rs_world *w = rs_open(&c, err, sizeof err);
  CHECK(w);
  const rs_pose at = {{4, 1, 0}, {1, 0, 0, 0}};
  const rs_id robot = rs_spawn(w, argv[3], NULL, &at, err, sizeof err);
  CHECK(robot);
  const size_t n = rs_visuals(w, v, 64);
  int meshes = 0, orange = 0;
  for (size_t i = 0; i < n; ++i) {
    if (v[i].shape == RS_SHAPE_MESH && strstr(v[i].mesh, "/tests/post.dae") && v[i].mesh[0] == '/') ++meshes;
    if (v[i].shape == RS_SHAPE_BOX && fabs(v[i].size[0] - 0.4) < 1e-9 && fabsf(v[i].diffuse[1] - 0.375f) < 1e-3f) ++orange; /* libsdformat makes it brighter */
  }
  printf("%d meshes, %d orange boxes\n", meshes, orange);
  CHECK(meshes == 2 && orange == 1);
  /* Its lowest point stands on the pose that was asked for; the base is 0.2 m high and lies around it. */
  CHECK(!err[0]);
  static rs_entity_pose p[256];
  int64_t t;
  const size_t all = rs_poses(w, p, 256, &t);
  for (size_t i = 0; i < all; ++i) if (p[i].id == robot) {
    printf("stands at %.4f\n", p[i].pose.p[2]);
    CHECK(fabs(p[i].pose.p[2] - HIGHER) < 1e-3);
  }
  rs_joint j[4];
  CHECK(rs_joints(w, robot, j, 4) == 2);
  const int turn = strcmp(j[0].name, "turn") ? 1 : 0;
  CHECK(!strcmp(j[turn].name, "turn") && j[turn].upper == 2 && j[!turn].slides);
  CHECK(!rs_move_joint(w, j[turn].id, RS_JOINT_HOLD, 1, err, sizeof err));
  CHECK(!rs_move_joint(w, j[!turn].id, RS_JOINT_HOLD, 0.2, err, sizeof err));
  rs_step(w, 1000);
  rs_joints(w, robot, j, 4);
  printf("turn %.3f, tip %.3f\n", j[turn].position, j[!turn].position);
  CHECK(fabs(j[turn].position - 1) < 0.01 && fabs(j[!turn].position - 0.2) < 0.01);

  /* A copy, as the editor makes it, and the text of the URDF itself. */
  CHECK(rs_model_sdf(w, robot, text, sizeof text, err, sizeof err) > 100 && strstr(text, "<model"));
  CHECK(rs_spawn(w, text, NULL, NULL, err, sizeof err) && rs_visuals(w, v, 64) == n + 3);
  CHECK(rs_spawn(w, "<robot name='r'><link name='l'><visual><geometry><sphere radius='1'/></geometry></visual></link></robot>", NULL, NULL, err, sizeof err));
  CHECK(rs_visuals(w, v, 64) == n + 4);
  CHECK(!rs_spawn(w, "/nowhere/robot.urdf", NULL, NULL, err, sizeof err) && strstr(err, "no file"));

  CHECK(rs_spawn(w, "<robot name='m'><link name='l'><visual><geometry><mesh filename='package://nowhere_pkg/a.stl'/></geometry></visual></link></robot>", NULL, NULL, err, sizeof err));
  CHECK(strstr(err, "nowhere_pkg") && rs_visuals(w, v, 64) == n + 4); /* left out, so that the saved world opens */

  /* Saved and opened again. */
  char saved[] = "/tmp/robosim_urdf_XXXXXX";
  CHECK(mkstemp(saved) >= 0);
  CHECK(!rs_save(w, saved, err, sizeof err));
  rs_close(w);
  c.world_file = saved;
  w = rs_open(&c, err, sizeof err);
  unlink(saved);
  CHECK(w);
  rs_step(w, 1);
  CHECK(rs_visuals(w, v, 64) == n + 4);
  rs_close(w);
  printf("urdf test passed\n");
  return 0;
}

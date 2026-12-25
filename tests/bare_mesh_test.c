/* Shapes for collisions from files without normals: the physics engine ends the program over them unless somebody works the normals out. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "robosim/core.h"

#define CHECK(x) \
  do { if (!(x)) return printf("FAIL line %d: %s (%s)\n", __LINE__, #x, err), 1; } while (0)

static double height(const rs_world *w, rs_id id) {
  rs_entity_pose poses[64];
  size_t n = rs_poses(w, poses, 64, NULL);
  for (size_t i = 0; i < n; i++)
    if (poses[i].id == id) return poses[i].pose.p[2];
  return NAN;
}

/* usage: bare_mesh_test WORLD SERVER_CONFIG MESH: MESH is a copy of the world's, so that nobody has read it yet. */
int main(int argc, char **argv) {
  char err[512] = "", sdf[2048];
  if (argc < 4) return 2;
  const rs_config c = {RS_ABI_VERSION, argv[1], argv[2], NULL};
  rs_world *w = rs_open(&c, err, sizeof err);
  CHECK(w);
  rs_entity entities[64];
  size_t n = rs_entities(w, entities, 64);
  rs_id box = 0;
  for (size_t i = 0; i < n; i++)
    if (!strcmp(entities[i].name, "box")) box = entities[i].id;
  CHECK(box);
  rs_step(w, 1500);
  CHECK(fabs(height(w, box) - 3.25) < 0.01);

  /* One that comes later and falls onto the first. */
  snprintf(sdf, sizeof sdf,
           "<sdf version='1.9'><model name='late'><link name='l'><inertial><mass>5</mass><inertia><ixx>2</ixx><iyy>2</iyy><izz>2</izz></inertia></inertial>"
           "<collision name='c'><geometry><mesh><scale>0.2 0.2 0.1</scale><uri>file://%s</uri></mesh></geometry></collision></link></model></sdf>", argv[3]);
  const rs_pose at = {{0.0, 1.2, 4}, {1, 0, 0, 0}};
  rs_id late = rs_spawn(w, sdf, NULL, &at, err, sizeof err);
  CHECK(late);
  rs_step(w, 1500);
  printf("the box at %.3f m, the late one at %.3f m\n", height(w, box), height(w, late));
  CHECK(fabs(height(w, late) - 3.3) < 0.02);
  rs_close(w);
  return 0;
}

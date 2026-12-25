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

/* A model of one body that the physics engine would end the program over: not taken, and the reason names the part. */
static int refused(rs_world *w, const char *shape, const char *mass, const char *reason) {
  char err[512] = "", sdf[2048];
  const rs_pose at = {{5, 5, 5}, {1, 0, 0, 0}};
  snprintf(sdf, sizeof sdf, "<sdf version='1.9'><model name='bad'><link name='arm'><inertial>%s</inertial><collision name='c'><geometry>%s</geometry></collision></link></model></sdf>",
           mass, shape);
  if (rs_spawn(w, sdf, NULL, &at, err, sizeof err)) return printf("taken: %s %s\n", shape, mass), 0;
  rs_step(w, 5);
  if (!strstr(err, reason) || !strstr(err, "arm")) return printf("for %s %s it says: %s\n", shape, mass, err), 0;
  return 1;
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

  const char *good = "<mass>1</mass><inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz></inertia>", *box_shape = "<box><size>1 1 1</size></box>";
  char mesh[1200], empty[1024];
  CHECK(refused(w, "<box><size>1 0 1</size></box>", good, "size of the box"));
  CHECK(refused(w, "<sphere><radius>1e30</radius></sphere>", good, "radius"));
  CHECK(refused(w, "<cylinder><radius>1</radius><length>nan</length></cylinder>", good, "length"));
  snprintf(mesh, sizeof mesh, "<mesh><scale>1 -1 1</scale><uri>file://%s</uri></mesh>", argv[3]);
  CHECK(refused(w, mesh, good, "scale"));
  snprintf(empty, sizeof empty, "%s.empty.obj", argv[3]);
  FILE *f = fopen(empty, "w");
  CHECK(f && fputs("v 0 0 0\nv 1 0 0\nv 0 1 0\n", f) >= 0 && !fclose(f));
  snprintf(mesh, sizeof mesh, "<mesh><uri>file://%s</uri></mesh>", empty);
  CHECK(refused(w, mesh, good, "no triangles"));
  CHECK(refused(w, box_shape, "<mass>1</mass><inertia><ixx>1e-30</ixx><iyy>1e-30</iyy><izz>1e-30</izz></inertia>", "moments of inertia"));
  CHECK(refused(w, box_shape, "<mass>1e300</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia>", "mass"));
  CHECK(refused(w, "<box><size>1 1 1</size></box></geometry></collision></link><link name='b'><collision name='c'><geometry><box><size>1 1 1</size></box></geometry></collision></link>"
                   "<joint name='arm_turn' type='revolute'><parent>arm</parent><child>b</child><axis><xyz>0 0 1</xyz><limit><lower>2</lower><upper>-1</upper></limit></axis></joint>"
                   "<link name='d'><collision name='c'><geometry><box><size>1 1 1</size></box>", good, "lower limit"));
  CHECK(fabs(height(w, late) - 3.3) < 0.02);
  rs_close(w);
  return 0;
}

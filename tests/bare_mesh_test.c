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

  /* what shines after sunset: a lamp with its light, windows that only look bright, and files that say too little */
  char shining[1024], beside[1100];
  rs_glow g;
  CHECK(!rs_mesh_glow(argv[3], &g) && !rs_mesh_glow(NULL, &g) && !rs_mesh_glow("", &g) && !rs_mesh_glow(argv[3], NULL));
  snprintf(shining, sizeof shining, "%s.shining.obj", argv[3]);
  snprintf(beside, sizeof beside, "%s.glow", shining);
  const char *const files[4] = {"1 0.6 0.3 60 1 500 28 0 0 -0.25\n", "1 0.8 0.5 3.5 0.3\n", "1 0.8 0.5 3.5 0.3 500 28\n", "1 0.8\n"};
  for (int i = 0; i < 4; i++) {
    FILE *out = fopen(beside, "w");
    CHECK(out && fputs(files[i], out) >= 0 && !fclose(out));
    memset(&g, 0, sizeof g);
    CHECK(rs_mesh_glow(shining, &g) == (i < 3));
    if (i == 0) CHECK(g.luminance == 60 && g.share == 1 && g.candela == 500 && g.range == 28 && g.at[2] == -0.25f);
    if (i == 1 || i == 2) CHECK(g.luminance == 3.5f && g.share == 0.3f && g.candela == 0 && g.range == 0);
  }

  /* car paint, glass, and copies in colours of their own */
  float hidden = -1;
  CHECK(rs_mesh_finish(argv[3], &hidden) == RS_FINISH_PLAIN && rs_mesh_finish(NULL, NULL) == RS_FINISH_PLAIN && hidden == -1);
  snprintf(beside, sizeof beside, "%s.finish", shining);
  const char *const finishes[5] = {"paint\n", "glass 0.6\n", "glass\n", "glass 7\n", "gold\n"};
  const rs_finish kinds[5] = {RS_FINISH_PAINT, RS_FINISH_GLASS, RS_FINISH_GLASS, RS_FINISH_GLASS, RS_FINISH_PLAIN};
  for (int i = 0; i < 5; i++) {
    FILE *out = fopen(beside, "w");
    CHECK(out && fputs(finishes[i], out) >= 0 && !fclose(out));
    hidden = -1;
    CHECK(rs_mesh_finish(shining, &hidden) == kinds[i]);
    CHECK(hidden == (i == 0 || i == 4 ? -1 : i == 1 ? 0.6f : 0.3f));
  }
  /* open water */
  rs_water sea;
  CHECK(!rs_mesh_water(NULL, &sea) && !rs_mesh_water(shining, &sea) && !rs_mesh_water(argv[3], &sea));
  const char *const waters[4] = {"water\n", "water\nclear 2.5\nfetch 800\nswell 0.6 90 -140\nmesh 4 600\n", "water\nclear\n", "water\nsalty 3\n"};
  for (int i = 0; i < 4; i++) {
    FILE *out = fopen(beside, "w");
    CHECK(out && fputs(waters[i], out) >= 0 && !fclose(out));
    memset(&sea, 0, sizeof sea);
    CHECK(rs_mesh_finish(shining, NULL) == RS_FINISH_WATER && rs_mesh_water(shining, &sea) == (i < 2));
    if (i == 0) CHECK(sea.clear == 8 && sea.fetch == 300000 && sea.swell[0] == 0 && sea.reach == 0);
    if (i == 1) CHECK(sea.clear == 2.5f && sea.fetch == 800 && sea.swell[1] == 90 && sea.swell[2] == -140 && sea.step == 4 && sea.reach == 600);
  }
  snprintf(beside, sizeof beside, "%s.instances", shining);
  FILE *many = fopen(beside, "w");
  CHECK(many && fputs("1 2 3 0.5 1\n\n4 5 6 0 2 0.1 0.2 0.3\nnothing\n7 8 9 0 1\n", many) >= 0 && !fclose(many));
  rs_instance copies[4];
  CHECK(rs_mesh_instances(shining, copies, 4) == 3 && copies[0].yaw == 0.5f && copies[0].color[1] == 1);
  CHECK(copies[1].scale == 2 && copies[1].color[2] == 0.3f && copies[2].x == 7 && copies[2].color[0] == 1);

  /* rain and snow fall between the branches of a tree, not through a thing that only stands there many times */
  char stem[1024], text[1500];
  const char *const names[3] = {"stem.obj", "stem.obj.instances", "crown.obj"};
  for (int tree = 1; tree >= 0; tree--) {
    for (int i = 0; i < 3; i++) {
      snprintf(stem, sizeof stem, "%s.%s_%s", argv[3], tree ? "ash" : "bin", names[i]);
      remove(stem);
      if (i == 2 && !tree) break;
      FILE *out = fopen(stem, "w");
      CHECK(out && fputs(i == 1 ? "0 0 0 0 1\n" : "v -1 -1 9\nv 1 -1 9\nv 1 1 9\nv -1 1 9\nf 1 2 3\nf 1 3 4\n", out) >= 0 && !fclose(out));
    }
    snprintf(text, sizeof text, "<sdf version='1.9'><model name='%s'><static>true</static><link name='l'><visual name='v'><geometry><mesh><uri>file://%s.%s_stem.obj</uri></mesh></geometry></visual></link></model></sdf>",
             tree ? "ash" : "bin", argv[3], tree ? "ash" : "bin");
    const rs_pose there = {{tree ? 20 : 30, 0, 0}, {1, 0, 0, 0}};
    CHECK(rs_spawn(w, text, NULL, &there, err, sizeof err));
    float top = 0;
    for (int i = 0; i < 100 && fabs(top - 9) > 0.01; i++) {
      rs_step(w, 2);
      CHECK(!rs_top(w, tree ? 20.2 : 30.2, 0.1, 1, 1, 1, &top));
    }
    if (tree ? top > 0.01 : fabs(top - 9) > 0.01) printf("%s: the highest thing is at %g m\n", tree ? "tree" : "post", top);
    CHECK(tree ? top < 0.01 : fabs(top - 9) < 0.01);
  }

  /* and what lies under water is not below a roof */
  for (int water = 0; water < 2; water++) {
    snprintf(stem, sizeof stem, "%s.%s.obj", argv[3], water ? "pond" : "lid");
    FILE *out = fopen(stem, "w");
    CHECK(out && fputs("v -1 -1 3\nv 1 -1 3\nv 1 1 3\nv -1 1 3\nf 1 2 3\nf 1 3 4\n", out) >= 0 && !fclose(out));
    strncat(stem, ".finish", sizeof stem - strlen(stem) - 1);
    out = fopen(stem, "w");
    CHECK(out && fputs(water ? "water\n" : "paint\n", out) >= 0 && !fclose(out));
    snprintf(text, sizeof text, "<sdf version='1.9'><model name='lid%d'><static>true</static><link name='l'><visual name='v'><geometry><mesh><uri>file://%s.%s.obj</uri></mesh></geometry></visual></link></model></sdf>",
             water, argv[3], water ? "pond" : "lid");
    const rs_pose there = {{40, 10 * water, 0}, {1, 0, 0, 0}};
    CHECK(rs_spawn(w, text, NULL, &there, err, sizeof err));
    rs_hit hit;
    const double from[3] = {40.2, 10 * water + 0.1, 20}, down[3] = {0, 0, -1};
    for (int i = 0; i < 100 && !(rs_raycast(w, from, down, 100, &hit) && fabs(hit.distance - 17) < 0.01); i++) rs_step(w, 2);
    CHECK(fabs(hit.distance - 17) < 0.01);
    float top = 9;
    CHECK(!rs_top(w, from[0], from[1], 1, 1, 1, &top) && (water ? top < 0.01 : fabs(top - 3) < 0.01));
  }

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

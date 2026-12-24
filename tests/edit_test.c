/* Checks editing: spawn, move, remove, save and reopen. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "robosim/core.h"

static int failures;
#define CHECK(x) ((x) ? (void)0 : (void)(failures++, printf("FAIL line %d: %s\n", __LINE__, #x)))

static const char *BALL =
    "<sdf version='1.9'><model name='ball'><link name='l'><inertial><mass>1</mass></inertial>"
    "<collision name='c'><geometry><sphere><radius>0.5</radius></sphere></geometry></collision>"
    "<visual name='v'><geometry><sphere><radius>0.5</radius></sphere></geometry></visual>"
    "</link></model></sdf>";

static rs_entity ents[64];
static rs_entity_pose poses[64];

static const rs_pose *pose_of(const rs_world *w, rs_id id) {
  size_t n = rs_poses(w, poses, 64, NULL);
  for (size_t i = 0; i < n; i++)
    if (poses[i].id == id) return &poses[i].pose;
  return NULL;
}

static rs_id id_of(const rs_world *w, const char *name) {
  size_t n = rs_entities(w, ents, 64);
  for (size_t i = 0; i < n; i++)
    if (ents[i].kind == RS_MODEL && !strcmp(ents[i].name, name)) return ents[i].id;
  return 0;
}

static int at(const rs_pose *p, double x, double y, double z) {
  return p && fabs(p->p[0] - x) < 0.01 && fabs(p->p[1] - y) < 0.01 && fabs(p->p[2] - z) < 0.01;
}

int main(int argc, char **argv) {
  if (argc != 4) return 2;
  char err[512] = "";
  rs_config c = {RS_ABI_VERSION, argv[1], argv[2], NULL};
  rs_world *w = rs_open(&c, err, sizeof err);
  if (!w) return printf("open failed: %s\n", err), 1;
  rs_set_paused(w, 1);
  uint64_t version = rs_scene_version(w);

  /* spawn while paused: visible at once, time stands still */
  rs_pose start = {{3, 0, 2}, {1, 0, 0, 0}};
  rs_id ball = rs_spawn(w, BALL, NULL, &start, err, sizeof err);
  CHECK(ball && ball == id_of(w, "ball") && at(pose_of(w, ball), 3, 0, 2));
  CHECK(rs_scene_version(w) > version && rs_sim_time_ns(w) == 0 && rs_paused(w));
  CHECK(rs_entities(w, NULL, 0) == 9 && rs_visuals(w, NULL, 0) == 3);

  /* a taken name gets a number */
  rs_pose second = {{-3, 0, 2}, {1, 0, 0, 0}};
  rs_id ball2 = rs_spawn(w, BALL, "ball", &second, err, sizeof err);
  CHECK(ball2 && ball2 == id_of(w, "ball_1"));

  /* move while paused */
  rs_pose moved = {{4, 1, 0.5}, {1, 0, 0, 0}};
  CHECK(rs_set_pose(w, ball, &moved, err, sizeof err) == 0);
  CHECK(at(pose_of(w, ball), 4, 1, 0.5));

  /* spawned models take part in physics */
  rs_set_paused(w, 0);
  CHECK(rs_step(w, 2000) == 0);
  CHECK(at(pose_of(w, ball), 4, 1, 0.5) && at(pose_of(w, ball2), -3, 0, 0.5));

  /* moving works while running and does not advance time */
  int64_t t = rs_sim_time_ns(w);
  CHECK(rs_set_pose(w, ball, &start, err, sizeof err) == 0);
  CHECK(at(pose_of(w, ball), 3, 0, 2) && rs_sim_time_ns(w) == t && !rs_paused(w));

  /* rays find models; the ball at 3, 0, 2 has a radius of 0.5 */
  const double from[3] = {3, -10, 2}, along[3] = {0, 2, 0}, up[3] = {0, 0, 1};
  rs_hit hit;
  CHECK(rs_raycast(w, from, along, 100, &hit) && hit.model == ball && fabs(hit.distance - 9.5) < 1e-6);
  CHECK(fabs(hit.point[1] + 0.5) < 1e-6 && !rs_raycast(w, from, along, 9, &hit) && !rs_raycast(w, from, up, 100, &hit));

  /* a copy made from the model's own text */
  static char text[100000];
  size_t length = rs_model_sdf(w, ball2, text, sizeof text, err, sizeof err);
  CHECK(length > 100 && length == strlen(text));
  rs_pose third = {{-6, 0, 2}, {1, 0, 0, 0}};
  rs_id copy = rs_spawn(w, text, NULL, &third, err, sizeof err);
  CHECK(copy && copy == id_of(w, "ball_1_1") && at(pose_of(w, copy), -6, 0, 2));
  CHECK(rs_remove(w, copy, err, sizeof err) == 0);

  /* twice as large and red: eight times the mass, found by rays; a lamp's light instead of its post */
  static char changed[100000];
  rs_change change = {2, 1, {0.9f, 0.1f, 0.2f}, 1};
  CHECK(rs_change_sdf(text, &change, changed, sizeof changed, err, sizeof err) == strlen(changed));
  CHECK(strstr(changed, "<mass>8</mass>") && strstr(changed, "<radius>1</radius>") && !strstr(changed, "<radius>0.5</radius>"));
  copy = rs_spawn(w, changed, "big", &third, err, sizeof err);
  const double side[3] = {-6, -10, 2};
  CHECK(copy && rs_raycast(w, side, along, 100, &hit) && hit.model == copy && fabs(hit.distance - 9) < 1e-6);
  static rs_visual visuals[16];
  const size_t count = rs_visuals(w, visuals, 16);
  int red = 0;
  for (size_t i = 0; i < count && i < 16; i++)
    red += visuals[i].has_material && fabs(visuals[i].diffuse[0] - 0.9) < 1e-6 && fabs(visuals[i].size[0] - 1) < 1e-9;
  CHECK(count == 5 && red == 1);
  CHECK(rs_remove(w, copy, err, sizeof err) == 0);
  change.scale = 1, change.brightness = 3;
  CHECK(rs_change_sdf("<sdf version='1.9'><model name='m'><link name='l'><visual name='v'/><light name='b' type='point'>"
                      "<intensity>0.5</intensity></light></link></model></sdf>", &change, changed, sizeof changed, err, sizeof err));
  CHECK(strstr(changed, "<intensity>1.5</intensity>") && strstr(changed, "<diffuse>0.9 0.1 0.2 1</diffuse>") && !strstr(changed, "material"));

  CHECK(rs_remove(w, ball2, err, sizeof err) == 0);
  CHECK(!id_of(w, "ball_1") && !pose_of(w, ball2) && rs_entities(w, NULL, 0) == 9);
  CHECK(rs_step(w, 1) == 0 && !id_of(w, "ball_1"));

  /* mistakes are reported and change nothing */
  rs_pose bad = {{NAN, 0, 0}, {1, 0, 0, 0}}, zero = {{0, 0, 0}, {0, 0, 0, 0}};
#define REFUSED(call) (err[0] = 0, CHECK((call) && err[0]))
  REFUSED(!rs_spawn(w, "<sdf version='1.9'><model name='x'/></sdf>", NULL, NULL, err, sizeof err));
  REFUSED(!rs_spawn(w, "not xml at all <", NULL, NULL, err, sizeof err));
  REFUSED(!rs_spawn(w, "model://no_such_model", NULL, NULL, err, sizeof err));
  REFUSED(!rs_spawn(w, BALL, NULL, &bad, err, sizeof err));
  REFUSED(rs_set_pose(w, ball, &zero, err, sizeof err));
  REFUSED(rs_set_pose(w, 999999, &start, err, sizeof err));
  REFUSED(rs_remove(w, ball2, err, sizeof err));
  REFUSED(!rs_model_sdf(w, ball2, text, sizeof text, err, sizeof err));
  REFUSED(rs_set_sun(w, along, err, sizeof err)); /* there is none */
  change.scale = -1;
  REFUSED(!rs_change_sdf(BALL, &change, changed, sizeof changed, err, sizeof err));
  change.scale = 2;
  REFUSED(!rs_change_sdf("<sdf version='1.9'><model name='m'><plugin name='p' filename='f'/></model></sdf>", &change, changed,
                         sizeof changed, err, sizeof err));
  REFUSED(rs_save(w, "/no/such/dir/w.sdf", err, sizeof err));
  CHECK(rs_entities(w, NULL, 0) == 9);

  /* save, reopen, compare */
  CHECK(rs_set_pose(w, ball, &moved, err, sizeof err) == 0);
  CHECK(rs_save(w, argv[3], err, sizeof err) == 0);
  rs_close(w);
  c.world_file = argv[3];
  w = rs_open(&c, err, sizeof err);
  if (!w) return printf("reopen failed: %s\n", err), 1;
  ball = id_of(w, "ball");
  CHECK(ball && at(pose_of(w, ball), 4, 1, 0.5) && rs_entities(w, NULL, 0) == 9);
  CHECK(rs_visuals(w, NULL, 0) == 3 && rs_step_size_ns(w) == 1000000);
  CHECK(!strcmp(rs_world_name(w), "drop"));
  CHECK(rs_step(w, 500) == 0 && at(pose_of(w, ball), 4, 1, 0.5));
  rs_close(w);
  printf(failures ? "%d failure(s)\n" : "all checks passed\n", failures);
  return failures != 0;
}

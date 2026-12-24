/* By hand: driving, joints with and without a controller, pulling. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "robosim/core.h"

#define CHECK(ok) \
  do { if (!(ok)) { fprintf(stderr, "FAIL line %d: %s (%s)\n", __LINE__, #ok, err); exit(1); } } while (0)

static char err[512];
static rs_world *w;

static rs_id find(const char *model, const char *name) {
  static rs_entity e[256];
  const size_t n = rs_entities(w, e, 256);
  rs_id top = 0;
  for (size_t i = 0; i < n; ++i) if (!e[i].parent && !strcmp(e[i].name, model)) top = e[i].id;
  if (!name) return top;
  for (size_t i = 0; i < n; ++i) if (e[i].parent == top && !strcmp(e[i].name, name)) return e[i].id;
  return 0;
}
static rs_pose pose(rs_id id) {
  static rs_entity_pose p[256];
  int64_t t;
  const size_t n = rs_poses(w, p, 256, &t);
  for (size_t i = 0; i < n; ++i) if (p[i].id == id) return p[i].pose;
  CHECK(0);
  return p[0].pose;
}
static rs_joint joint(const char *model, const char *name) {
  rs_joint j[8];
  const size_t n = rs_joints(w, find(model, 0), j, 8);
  for (size_t i = 0; i < n && i < 8; ++i) if (!strcmp(j[i].name, name)) return j[i];
  CHECK(0);
  return j[0];
}

int main(int argc, char **argv) {
  CHECK(argc == 3);
  rs_config c = {RS_ABI_VERSION, argv[1], argv[2], NULL};
  w = rs_open(&c, err, sizeof err);
  CHECK(w);
  rs_step(w, 10);

  /* Driving. */
  const rs_id car = find("car", 0), crate = find("crate", 0), arm = find("arm", 0);
  CHECK(rs_drives(w, car) == RS_DRIVE_GROUND && rs_drives(w, crate) == RS_DRIVE_NONE);
  CHECK(rs_joints(w, car, NULL, 0) == 0); /* the wheels are not for hands */
  usleep(300000);
  const double ahead[3] = {0.5, 0, 0}, none[3] = {0, 0, 0}, left[3] = {0, 0, 0.8};
  CHECK(!rs_drive(w, car, ahead, none, err, sizeof err));
  usleep(100000);
  const double x0 = pose(car).p[0];
  rs_step(w, 500);
  const double way = pose(car).p[0] - x0;
  printf("drove %.3f m in 2 s\n", way);
  CHECK(way > 0.8 && way < 1.05 && fabs(pose(car).p[1]) < 0.02);
  CHECK(!rs_drive(w, car, none, left, err, sizeof err));
  usleep(100000);
  rs_step(w, 250);
  const rs_pose turned = pose(car);
  CHECK(2 * atan2(turned.q[3], turned.q[0]) > 0.6);
  rs_drive(w, car, none, none, err, sizeof err);
  CHECK(rs_drive(w, crate, ahead, none, err, sizeof err) != 0 && strstr(err, "velocity"));

  /* Joints without a controller are brought to a place, stay there against gravity, and fall when free. */
  rs_joint many[8];
  CHECK(rs_joints(w, arm, many, 8) == 3);
  rs_joint shoulder = joint("arm", "shoulder");
  const rs_joint slide = joint("arm", "slide"), table = joint("arm", "turntable");
  CHECK(slide.slides && !slide.endless && table.endless && fabs(shoulder.upper - 1.2) < 1e-9);
  CHECK(!rs_move_joint(w, shoulder.id, RS_JOINT_HOLD, -0.6, err, sizeof err));
  CHECK(!rs_move_joint(w, slide.id, RS_JOINT_HOLD, 0.9, err, sizeof err)); /* its end is at 0.2 */
  CHECK(!rs_move_joint(w, table.id, RS_JOINT_HOLD, 2, err, sizeof err));
  rs_step(w, 500);
  const double before = joint("arm", "turntable").position;
  rs_step(w, 250);
  shoulder = joint("arm", "shoulder");
  printf("shoulder %.4f, slide %.4f, turntable %.3f rad/s\n", shoulder.position, joint("arm", "slide").position, joint("arm", "turntable").position - before);
  CHECK(shoulder.held && fabs(shoulder.position + 0.6) < 0.01 && fabs(joint("arm", "slide").position - 0.2) < 0.005);
  CHECK(fabs(joint("arm", "turntable").position - before - 2) < 0.05);
  CHECK(!rs_move_joint(w, shoulder.id, RS_JOINT_FREE, 0, err, sizeof err));
  rs_step(w, 750);
  shoulder = joint("arm", "shoulder");
  printf("free: %.3f\n", shoulder.position);
  CHECK(!shoulder.held && shoulder.position > 1.1);

  /* One with a controller gets the value on its topic. */
  rs_joint hinge = joint("rudder", "hinge");
  usleep(300000);
  CHECK(!rs_move_joint(w, hinge.id, RS_JOINT_HOLD, 0.4, err, sizeof err));
  usleep(100000);
  rs_step(w, 1000);
  hinge = joint("rudder", "hinge");
  printf("hinge %.4f\n", hinge.position);
  CHECK(fabs(hinge.position - 0.4) < 0.02);
  CHECK(rs_move_joint(w, 999999, RS_JOINT_HOLD, 0, err, sizeof err) != 0);

  /* Pulling: up from a corner, then let go. What is static stays. */
  const rs_id body = find("crate", "l");
  const double corner[3] = {3.2, 0.2, 0.5}, up[3] = {3.2, 0.2, 2};
  CHECK(!rs_pull(w, body, corner, up));
  rs_step(w, 1500);
  printf("crate at %.3f\n", pose(crate).p[2]);
  CHECK(pose(crate).p[2] > 1 && pose(crate).p[2] < 2);
  rs_let_go(w);
  rs_step(w, 1000);
  CHECK(pose(crate).p[2] < 0.5);
  const rs_id rock = find("rock", 0);
  const double top[3] = {5, 0, 0.5}, away[3] = {5, 0, 3};
  CHECK(!rs_pull(w, find("rock", "l"), top, away));
  rs_step(w, 100);
  CHECK(pose(rock).p[2] == 0.25);
  rs_let_go(w);
  rs_close(w);
  printf("hands test passed\n");
  return 0;
}

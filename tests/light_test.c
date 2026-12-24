/* Checks lights, sky and geographic origin, before and after saving. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "robosim/core.h"

static int failures;
#define CHECK(x) ((x) ? (void)0 : (void)(failures++, printf("FAIL %s line %d: %s\n", stage, __LINE__, #x)))
#define NEAR(a, b) (fabs((double)(a) - (double)(b)) < 1e-5)

static void check(const rs_world *w, const char *stage) {
  rs_light l[4];
  rs_entity e[16];
  rs_entity_pose p[16];
  size_t n = rs_entities(w, e, 16);
  rs_poses(w, p, 16, NULL);
  CHECK(n == 4 && rs_lights(w, l, 4) == 2);
  for (int i = 0; i < 2; i++) {
    size_t k = 0;
    while (k < n && e[k].id != l[i].id) k++;
    CHECK(k < n && e[k].kind == RS_LIGHT);
    if (k == n) continue;
    if (l[i].type == RS_LIGHT_DIRECTIONAL) {
      CHECK(!strcmp(e[k].name, "sun") && e[k].parent == 0 && l[i].on && l[i].cast_shadows);
      CHECK(NEAR(l[i].intensity, 0.8) && NEAR(l[i].diffuse[1], 0.9));
      CHECK(NEAR(l[i].direction[1], 0.6) && NEAR(l[i].direction[2], -0.8));
    } else {
      CHECK(l[i].type == RS_LIGHT_SPOT && !strcmp(e[k].name, "spot") && !l[i].cast_shadows);
      CHECK(NEAR(l[i].inner_angle, 0.5) && NEAR(l[i].outer_angle, 1.0) && NEAR(l[i].range, 20));
      CHECK(NEAR(p[k].pose.p[0], 1) && NEAR(p[k].pose.p[1], 2) && NEAR(p[k].pose.p[2], 3));
    }
  }
  rs_environment v;
  rs_get_environment(w, &v);
  CHECK(NEAR(v.ambient[2], 0.3) && NEAR(v.background[0], 0.4));
  CHECK(v.sky && NEAR(v.time_of_day, 15));
  CHECK(v.has_origin && NEAR(v.latitude, 39.9) && NEAR(v.longitude, 32.8) && NEAR(v.elevation, 900));
  CHECK(NEAR(v.weather.visibility, 300) && NEAR(v.weather.rain, 8) && NEAR(v.weather.clouds, 0.5) && v.weather.wet == 1);
  CHECK(NEAR(v.extinction, 3.912 / 300 + 1.076 * pow(8, 0.67) / 4343));
}

int main(int argc, char **argv) {
  if (argc != 4) return 2;
  char err[512] = "";
  const char *stage = "save";
  for (int pass = 0; pass < 2; pass++) {
    rs_config c = {RS_ABI_VERSION, pass ? argv[3] : argv[1], argv[2], NULL};
    rs_world *w = rs_open(&c, err, sizeof err);
    if (!w) return printf("open failed: %s\n", err), 1;
    check(w, pass ? "reopened" : "original");
    if (!pass) CHECK(rs_save(w, argv[3], err, sizeof err) == 0);
    rs_close(w);
  }
  /* the sun turns, by the direction that counts in the world, and is saved so */
  stage = "turned";
  rs_config c = {RS_ABI_VERSION, argv[1], argv[2], NULL};
  rs_world *w = rs_open(&c, err, sizeof err);
  if (!w) return printf("open failed: %s\n", err), 1;
  const double evening[3] = {0, 3, -1}, nowhere[3] = {0, 0, 0};
  const uint64_t version = rs_scene_version(w);
  CHECK(rs_set_sun(w, nowhere, err, sizeof err) != 0 && rs_scene_version(w) == version);
  CHECK(rs_set_sun(w, evening, err, sizeof err) == 0 && rs_scene_version(w) > version);
  rs_environment v;
  rs_weather clear = {0, 0, 0.25, 0.5, 0, 0}, wrong = {0, 0, 2, 0, 0, 0};
  CHECK(rs_set_weather(w, &wrong, err, sizeof err) != 0 && strstr(err, "clouds"));
  rs_get_environment(w, &v);
  CHECK(v.weather.rain == 8);
  CHECK(rs_set_weather(w, &clear, err, sizeof err) == 0);
  for (int pass = 0; w && pass < 2; pass++) {
    rs_get_environment(w, &v);
    CHECK(v.extinction == 0 && v.weather.visibility == 0 && v.weather.rain == 0 && NEAR(v.weather.clouds, 0.25) && NEAR(v.weather.wet, 0.5));
    rs_light l[4];
    const size_t n = rs_lights(w, l, 4);
    CHECK(n == 2);
    for (size_t i = 0; i < n; i++)
      if (l[i].type == RS_LIGHT_DIRECTIONAL) CHECK(NEAR(l[i].direction[1], 0.948683) && NEAR(l[i].direction[2], -0.316228));
    if (!pass) CHECK(rs_save(w, argv[3], err, sizeof err) == 0);
    rs_close(w);
    c.world_file = argv[3];
    w = pass ? NULL : rs_open(&c, err, sizeof err);
    stage = "turned and saved";
  }
  printf(failures ? "%d failure(s)\n" : "all checks passed\n", failures);
  return failures != 0;
}

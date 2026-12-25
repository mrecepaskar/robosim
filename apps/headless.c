/* Runs a world without a window. Plain C on purpose: it proves the core needs
 * nothing from its host's C++ runtime. */
#define _GNU_SOURCE
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "robosim/core.h"

static volatile sig_atomic_t stop;
static void on_signal(int s) { (void)s; stop = 1; }

static double now(void) {
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return t.tv_sec + t.tv_nsec * 1e-9;
}

int main(int argc, char **argv) {
  const char *world = NULL, *config = NULL, *track = NULL, *record = NULL;
  double speed = -1, duration = INFINITY;
  for (int i = 1; i < argc; i++) {
    if (!strcmp(argv[i], "--config") && i + 1 < argc) config = argv[++i];
    else if (!strcmp(argv[i], "--track") && i + 1 < argc) track = argv[++i];
    else if (!strcmp(argv[i], "--record") && i + 1 < argc) record = argv[++i];
    else if (!strcmp(argv[i], "--speed") && i + 1 < argc) speed = atof(argv[++i]);
    else if (!strcmp(argv[i], "--duration") && i + 1 < argc) duration = atof(argv[++i]);
    else if (argv[i][0] != '-') world = argv[i];
    else world = NULL, argc = 0;
  }
  if (!world) {
    fprintf(stderr, "usage: robosim-headless WORLD.sdf [--config FILE] [--speed X]\n"
                    "                        [--duration SIM_SECONDS] [--track MODEL]\n"
                    "                        [--record NEW_FOLDER]\n"
                    "A folder with a recording in the place of the world plays it.\n"
                    "--speed 0 runs without a limit; the default follows the world.\n");
    return 2;
  }
  signal(SIGINT, on_signal);
  signal(SIGTERM, on_signal);

  rs_tell_crashes(getenv("ROBOSIM_CRASH_FILE"));
  char err[512] = "";
  rs_config c = {RS_ABI_VERSION, world, config, record};
  rs_world *w = rs_open(&c, err, sizeof err);
  if (!w) {
    fprintf(stderr, "robosim: %s\n", err);
    return 1;
  }
  signal(SIGINT, on_signal); /* the engine may install its own handlers */
  signal(SIGTERM, on_signal);
  const double dt = rs_step_size_ns(w) * 1e-9;
  printf("world=%s step=%.4f entities=%zu visuals=%zu\n", rs_world_name(w), dt,
         rs_entities(w, NULL, 0), rs_visuals(w, NULL, 0));
  if (track) printf("t,x,y,z\n");
  fflush(stdout);

  const double start = now();
  double deadline = start;
  double busy = 0, next_print = 0, sim = 0;
  static rs_entity ents[4096];
  static rs_entity_pose poses[4096];
  while (!stop && sim < duration) {
    const double rate = speed >= 0 ? speed : rs_requested_rtf(w);
    if (rate > 0 || rs_paused(w)) {
      double wait = deadline - now();
      if (wait > 0) {
        struct timespec t = {(time_t)wait, (long)((wait - (time_t)wait) * 1e9)};
        nanosleep(&t, NULL);
      } else if (wait < -0.1) {
        deadline = now(); /* too far behind to catch up */
      }
      deadline += rate > 0 ? dt / rate : dt;
    }
    double t0 = now();
    if (rs_step(w, 1)) break;
    busy += now() - t0;
    sim = rs_sim_time_ns(w) * 1e-9;
    if (track && sim >= next_print) {
      size_t n = rs_entities(w, ents, 4096), m = rs_poses(w, poses, 4096, NULL);
      for (size_t i = 0; i < n && i < m && i < 4096; i++)
        if (ents[i].kind == RS_MODEL && !strcmp(ents[i].name, track))
          printf("%.3f,%.4f,%.4f,%.4f\n", sim, poses[i].pose.p[0], poses[i].pose.p[1],
                 poses[i].pose.p[2]);
      fflush(stdout);
      next_print += 0.1;
    }
  }
  fprintf(stderr, "sim=%.2fs wall=%.2fs rtf=%.3f step=%.3fms\n", sim, now() - start,
          sim / (now() - start), sim > 0 ? busy / (sim / dt) * 1e3 : 0);
  rs_close(w);
  return 0;
}

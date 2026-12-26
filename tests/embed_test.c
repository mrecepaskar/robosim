/* Loads the core the way Unreal does: into its own link namespace, called from
 * threads that the host's C library made. */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <malloc.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>

#include "robosim/core.h"

static char **args;
static void *core;
static rs_world *world;

#define FN(name) ((__typeof__(&name))dlsym(core, #name))
#define CHECK(ok) \
  do { if (!(ok)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #ok); exit(1); } } while (0)

static void *simulate(void *unused) {
  char err[512] = "";
  rs_config config = {RS_ABI_VERSION, args[2], args[3], NULL};
  world = FN(rs_open)(&config, err, sizeof err);
  if (!world) fprintf(stderr, "%s\n", err);
  CHECK(world);
  for (int i = 0; i < 200; i++) CHECK(FN(rs_step)(world, 1) == 0);
  return unused;
}

static void *read_mesh(void *unused) {
  char err[512] = "";
  const rs_mesh *mesh = FN(rs_mesh_load)(args[4], NULL, 0, err, sizeof err);
  CHECK(mesh && mesh->submesh_count == 1);
  FN(rs_mesh_free)(mesh);
  return unused;
}

/* Rain on the glass of a camera, picture after picture. A thread that begins and ends in the core takes memory from the heap of
 * the host and gives it back to the core's (src/parallel.hpp). Then the host's grows. */
static void *film(void *unused) {
  char err[512] = "";
  rs_config config = {RS_ABI_VERSION, args[5], args[3], NULL};
  rs_world *rain = FN(rs_open)(&config, err, sizeof err);
  if (!rain) fprintf(stderr, "%s\n", err);
  CHECK(rain);
  rs_camera camera;
  CHECK(FN(rs_cameras)(rain, &camera, 1) >= 1 && camera.color);
  const size_t size = (size_t)3 * camera.width * camera.height;
  unsigned char *pixels = calloc(1, size);
  for (size_t i = 0; i < size / 2; i++) pixels[i] = 200;
  size_t before = 0;
  for (int i = 0; i < 600; i++) {
    if (i == 100) before = mallinfo2().uordblks;
    CHECK(FN(rs_step)(rain, 1) == 0);
    if (FN(rs_publish_image)(rain, camera.id, RS_IMAGE_RGB8, FN(rs_sim_time_ns)(rain), pixels, size, err, sizeof err)) fprintf(stderr, "%s\n", err), exit(1);
  }
  const long more = (long)(mallinfo2().uordblks - before);
  printf("the heap of the host has %ld bytes more after 500 pictures\n", more);
  CHECK(more < 10000);
  free(pixels);
  FN(rs_close)(rain);
  return unused;
}

int main(int argc, char **argv) {
  CHECK(argc == 6);
  args = argv;
  core = dlmopen(LM_ID_NEWLM, argv[1], RTLD_NOW | RTLD_LOCAL);
  if (!core) fprintf(stderr, "%s\n", dlerror());
  CHECK(core);
  pthread_t t;
  CHECK(!pthread_create(&t, NULL, read_mesh, NULL) && !pthread_join(t, NULL));
  CHECK(!pthread_create(&t, NULL, simulate, NULL) && !pthread_join(t, NULL));
  CHECK(FN(rs_sim_time_ns)(world) == 200000000);
  FN(rs_close)(world);
  CHECK(!pthread_create(&t, NULL, film, NULL) && !pthread_join(t, NULL));
  puts("embed: ok");
  return 0;
}

// A recorded run has to play as it was: movement, ground, and nothing but the recording moves things.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "robosim/core.h"

namespace {
int failures = 0;
void True(const char *what, bool ok) {
  std::printf("%-4s %s\n", ok ? "ok" : "FAIL", what);
  failures += !ok;
}
char err[512];

struct Run {
  std::vector<double> heights;  // of the first model that moves, every 20 ms
  std::vector<rs_ground_layer> layers;
  std::string photo, name;
  size_t entities = 0;
};

Run Watch(const char *world_file, const char *config_file, const char *record) {
  Run run;
  rs_config config{RS_ABI_VERSION, world_file, config_file, record};
  rs_world *w = rs_open(&config, err, sizeof err);
  if (!w) return std::printf("%s\n", err), ++failures, run;
  run.name = rs_world_name(w);
  std::vector<rs_visual> visuals(rs_visuals(w, nullptr, 0));
  rs_visuals(w, visuals.data(), visuals.size());
  for (const auto &v : visuals)
    if (v.shape == RS_SHAPE_HEIGHTMAP)
      if (const auto *h = rs_heightmap_load(w, v.id, err, sizeof err)) {
        run.layers.assign(h->layers, h->layers + h->layer_count);
        run.photo = h->photo;
        rs_heightmap_free(h);
      }
  std::vector<rs_entity> entities(run.entities = rs_entities(w, nullptr, 0));
  rs_entities(w, entities.data(), entities.size());
  int64_t next = 0;
  while (rs_sim_time_ns(w) < 1'000'000'000) {
    rs_step(w, 1);
    if (rs_sim_time_ns(w) < next) continue;
    next += 20'000'000;
    std::vector<rs_entity_pose> poses(rs_poses(w, nullptr, 0, nullptr));
    rs_poses(w, poses.data(), poses.size(), nullptr);
    double sum = 0;
    for (size_t i = 0; i < poses.size() && i < entities.size(); ++i)
      if (entities[i].kind == RS_MODEL) sum += poses[i].pose.p[2];
    run.heights.push_back(sum);
  }
  rs_close(w);
  return run;
}
}  // namespace

// The sky of the recorded world, and another one while it plays.
void Sky(const char *recording, const char *config_file) {
  rs_config config{RS_ABI_VERSION, recording, config_file, nullptr};
  rs_world *w = rs_open(&config, err, sizeof err);
  if (!w) return std::printf("%s\n", err), void(++failures);
  char told[4096] = "";
  rs_environment e{};
  rs_step(w, 5), rs_get_environment(w, &e);
  True("the sky of the recorded world", std::fabs(e.weather.clouds - 0.25) < 1e-9 && e.weather.rain == 0);
  True("rain can be asked for", !rs_tell(w, "weather", "sky=heavy_rain", told, sizeof told));
  rs_step(w, 5), rs_get_environment(w, &e);
  True("it rains while the recording plays", e.weather.rain == 20 && e.weather.clouds == 1);
  True("frost can be asked for", !rs_tell(w, "temperature", "ground=-20", told, sizeof told));
  rs_step(w, 5), rs_get_environment(w, &e);
  True("and the rain is snow", e.weather.rain == 0 && e.weather.snow == 20);
  rs_close(w);
}

// Recorded where the models lie in one folder, played where they lie in another, as on the computer of a friend.
void Moved(const std::string &folder, const char *config_file) {
  namespace fs = std::filesystem;
  const fs::path here = fs::path(__FILE__).parent_path();
  fs::remove_all(folder);
  fs::create_directories(folder + "/ada/block/meshes"), fs::create_directories(folder + "/ada/hill"), fs::create_directory(folder + "/bob");
  fs::copy_file(here / "cube.obj", folder + "/ada/block/meshes/cube.obj");
  for (const auto &f : fs::directory_iterator(here / "ground")) fs::copy(f, folder + "/ada/hill/" + f.path().filename().string());
  std::string image;
  for (const auto &f : fs::directory_iterator(folder + "/ada/hill"))
    if (f.path().extension() == ".png") image = f.path().filename().string();
  const auto model = [&](const std::string &name, const std::string &shape) {
    std::ofstream(folder + "/ada/" + name + "/model.config") << "<model><name>" << name << "</name><sdf version='1.9'>model.sdf</sdf></model>";
    std::ofstream(folder + "/ada/" + name + "/model.sdf") << "<sdf version='1.9'><model name='" << name << "'><static>true</static><link name='l'><visual name='v'><geometry>" << shape
                                                         << "</geometry></visual></link></model></sdf>";
  };
  model("block", "<mesh><uri>model://block/meshes/cube.obj</uri></mesh>");
  model("hill", "<heightmap><uri>model://hill/" + image + "</uri><size>10 10 1</size><robosim:photo>model://hill/" + image + "</robosim:photo></heightmap>");
  std::ofstream(folder + "/world.sdf") << "<sdf version='1.9'><world name='w'><include><uri>model://block</uri></include><include><uri>model://hill</uri></include></world></sdf>";
  setenv("GZ_SIM_RESOURCE_PATH", (folder + "/ada:" + folder + "/bob").c_str(), 1);
  Watch((folder + "/world.sdf").c_str(), config_file, (folder + "/recording").c_str());
  for (const char *name : {"block", "hill"}) fs::rename(folder + "/ada/" + name, folder + "/bob/" + name);
  const std::string recording = folder + "/recording";
  rs_config config{RS_ABI_VERSION, recording.c_str(), config_file, nullptr};
  rs_world *w = rs_open(&config, err, sizeof err);
  if (!w) return std::printf("%s\n", err), void(++failures);
  std::vector<rs_visual> visuals(rs_visuals(w, nullptr, 0));
  rs_visuals(w, visuals.data(), visuals.size());
  True("both models are there", visuals.size() == 2);
  for (const auto &v : visuals) True("a recording finds its models in another folder", std::string(v.mesh).find("/bob/") != std::string::npos);
  for (const auto &v : visuals)
    if (v.shape == RS_SHAPE_HEIGHTMAP) {
      const auto *h = rs_heightmap_load(w, v.id, err, sizeof err);
      True("and the photo of the ground", h && std::string(h->photo).find("/bob/hill/") != std::string::npos);
      if (h) rs_heightmap_free(h);
    }
  rs_close(w);
  fs::remove_all(folder);
}

int main(int argc, char **argv) {
  if (argc < 4) return 2;
  std::filesystem::remove_all(argv[3]);
  const Run live = Watch(argv[1], argv[2], argv[3]);
  const Run played = Watch(argv[3], argv[2], nullptr);
  True("the same world", played.name == live.name && played.entities == live.entities);
  double most = 0;
  for (size_t i = 0; i < live.heights.size() && i < played.heights.size(); ++i)
    most = std::fmax(most, std::fabs(live.heights[i] - played.heights[i]));
  std::printf("%zu and %zu moments, heights differ by at most %.4f m, fell %.2f m\n", live.heights.size(), played.heights.size(), most,
              live.heights.front() - live.heights.back());
  // One state every 4 ms is kept: at 10 m/s that is 4 cm.
  True("the same movement", live.heights.size() == played.heights.size() && most < 0.08 && live.heights.front() - live.heights.back() > 0.3);
  True("the same ground", !live.layers.empty() && live.layers.size() == played.layers.size() && live.photo == played.photo);
  for (size_t i = 0; i < live.layers.size() && i < played.layers.size(); ++i)
    True("  layer", live.layers[i].size == played.layers[i].size && live.layers[i].slope == played.layers[i].slope &&
                        live.layers[i].min_height == played.layers[i].min_height && std::string(live.layers[i].diffuse) == played.layers[i].diffuse);
  Sky(argv[3], argv[2]);
  rs_config again{RS_ABI_VERSION, argv[1], argv[2], argv[3]};
  True("an old recording is not overwritten", !rs_open(&again, err, sizeof err));
  std::filesystem::remove_all(argv[3]);
  Moved(std::string(argv[3]) + "_moved", argv[2]);
  return failures != 0;
}

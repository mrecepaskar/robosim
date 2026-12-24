#include "dataset.hpp"

#include <png.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <unordered_map>

#include "camera.hpp"
#include "ray_sensors.hpp"
#include "rays.hpp"

namespace robosim {
namespace fs = std::filesystem;
namespace {

constexpr double kLargest = 20;   // metres; without labels, larger models are part of the landscape
constexpr size_t kFewest = 9;     // pixels that a thing needs to count
constexpr size_t kWaiting = 6;    // pictures

template <typename... A>
std::string Format(const char *format, A... values) {
  char text[512];
  std::snprintf(text, sizeof text, format, values...);
  return text;
}

std::string InQuotes(const std::string &s) {
  std::string out = "\"";
  for (const char c : s) {
    if (c == '"' || c == '\\') out += '\\';
    if (static_cast<unsigned char>(c) < 32) out += Format("\\u%04x", c);
    else out += c;
  }
  return out + '"';
}

// "barrel_12" and "barrel (2)" are barrels.
std::string Kind(std::string name) {
  size_t end = name.size();
  while (end > 0 && std::strchr("0123456789_-() ", name[end - 1])) --end;
  return end ? name.substr(0, end) : name;
}

// Rows of 8-bit colours or 16-bit grey.
void WritePng(const fs::path &path, uint32_t width, uint32_t height, const void *data, bool color) {
  const std::unique_ptr<std::FILE, int (*)(std::FILE *)> file(std::fopen(path.c_str(), "wb"), std::fclose);
  if (!file) throw std::runtime_error("cannot write " + path.string());
  png_structp png = png_create_write_struct(PNG_LIBPNG_VER_STRING, nullptr, nullptr, nullptr);
  png_infop info = png ? png_create_info_struct(png) : nullptr;
  if (!info || setjmp(png_jmpbuf(png))) {
    png_destroy_write_struct(&png, &info);
    throw std::runtime_error("cannot write " + path.string());
  }
  png_init_io(png, file.get());
  png_set_IHDR(png, info, width, height, color ? 8 : 16, color ? PNG_COLOR_TYPE_RGB : PNG_COLOR_TYPE_GRAY, PNG_INTERLACE_NONE,
               PNG_COMPRESSION_TYPE_DEFAULT, PNG_FILTER_TYPE_DEFAULT);
  png_set_compression_level(png, 2);
  png_set_filter(png, 0, color ? PNG_FILTER_SUB : PNG_FILTER_UP);
  png_write_info(png, info);
  if (!color) png_set_swap(png);  // PNG has the high byte first
  const auto *rows = static_cast<const uint8_t *>(data);
  for (uint32_t y = 0; y < height; ++y) png_write_row(png, rows + size_t{y} * width * (color ? 3 : 2));
  png_write_end(png, nullptr);
  png_destroy_write_struct(&png, &info);
}

void WriteText(const fs::path &path, const std::string &text) {
  const fs::path part = path.string() + ".part";  // so that nobody ever reads half of it
  {
    std::ofstream file(part, std::ios::binary);
    file << text;
    if (!file.flush()) throw std::runtime_error("cannot write " + path.string());
  }
  fs::rename(part, path);
}

std::string Numbers(const double *v, size_t n) {
  std::string out = "[";
  for (size_t i = 0; i < n; ++i) out += Format(i ? ", %.6g" : "%.6g", v[i]);
  return out + "]";
}

}  // namespace

struct Collector::Writer {
  fs::path folder;
  std::string world;

  struct Class {
    int id;  // in COCO
    std::string name;
  };
  std::vector<Class> classes;  // their places are the numbers in YOLO

  struct Thing {
    rs_id owner, model;
    int label;  // 0: goes by its name
    std::string kind;
    std::vector<rs_id> visuals;
  };
  std::shared_ptr<const Scene> scene;
  std::unique_ptr<RayScene> rays;
  std::vector<Thing> things;
  std::unordered_map<rs_id, uint32_t> thing_of;  // of a visual, from 1
  std::unordered_map<rs_id, const rs_entity *> entities;

  struct Camera {
    std::string name, about;
    uint64_t count = 0;
  };
  std::map<rs_id, Camera> cameras;
  std::set<std::string> names;
  // annotations.json grows at its end: new annotations go over the tail, and a new tail behind them, so
  // that the file is whole again every second, however long it gets.
  std::unique_ptr<std::FILE, int (*)(std::FILE *)> list{nullptr, std::fclose};
  long tail = 0;
  std::string images, annotations;  // all the images; the annotations that are not in the file yet
  uint64_t image_count = 0, annotation_count = 0;
  std::chrono::steady_clock::time_point saved{};

  rs_id Top(rs_id id) const {
    for (auto e = entities.find(id); e != entities.end() && e->second->parent; e = entities.find(id)) id = e->second->parent;
    return id;
  }

  size_t ClassOf(int id, const std::string &name) {
    for (size_t i = 0; i < classes.size(); ++i)
      if (id ? classes[i].id == id : classes[i].name == name) return i;
    classes.push_back({id ? id : static_cast<int>(classes.size()) + 1, name});
    return classes.size() - 1;
  }

  void SetScene(const Snapshot &now) {
    if (scene == now.scene) return void(rays->Move(now.poses));
    scene = now.scene;
    rays = std::make_unique<RayScene>(scene->visuals);
    rays->Move(now.poses);
    entities.clear(), things.clear(), thing_of.clear();
    for (const auto &e : scene->entities) entities[e.id] = &e;
    const auto name_of = [&](rs_id id) { const auto e = entities.find(id); return e == entities.end() ? std::string("thing") : Kind(e->second->name); };
    const bool labelled = scene->marks && std::any_of(scene->marks->marks.begin(), scene->marks->marks.end(), [](const Mark &m) { return m.label != 0; });
    std::map<rs_id, std::vector<rs_id>> parts;  // sorted, so that numbers do not depend on chance
    std::map<rs_id, int> labels;
    for (const auto &v : scene->visuals) {
      const Mark *mark = labelled ? &scene->marks->Of(v.id) : nullptr;
      if (labelled && !mark->label) continue;
      const rs_id owner = labelled ? mark->owner : Top(v.id);
      parts[owner].push_back(v.id);
      labels[owner] = labelled ? mark->label : 0;
    }
    for (auto &[owner, visuals] : parts) {
      if (!labelled) {
        Box3 all;
        bool bounded = true;
        for (const rs_id v : visuals) {
          const Box3 box = rays->Bounds(v);
          if (box.lo[0] > box.hi[0]) bounded = false;
          all.Add(box);
        }
        for (int k = 0; k < 3; ++k) bounded = bounded && all.hi[k] - all.lo[k] <= kLargest;
        if (!bounded) continue;
      }
      things.push_back({owner, Top(owner), labels[owner], name_of(owner), std::move(visuals)});
      for (const rs_id v : things.back().visuals) thing_of[v] = static_cast<uint32_t>(things.size());
    }
  }

  Camera &CameraOf(rs_id id, const CameraLook &look) {
    auto [at, is_new] = cameras.try_emplace(id);
    Camera &c = at->second;
    if (!is_new) return c;
    const auto name = [&](rs_id of) { const auto e = entities.find(of); return e == entities.end() ? std::string("camera") : std::string(e->second->name); };
    std::string base = name(Top(id)) + "_" + name(id);
    for (char &ch : base)
      if (!std::isalnum(static_cast<unsigned char>(ch)) && ch != '-' && ch != '.') ch = '_';
    if (base[0] == '.') base[0] = '_';
    c.name = base;
    for (int n = 2; !names.insert(c.name).second; ++n) c.name = base + "_" + std::to_string(n);
    c.about = Format("{\"name\": %s, \"width\": %u, \"height\": %u, \"model\": \"%s\", \"fx\": %.9g, \"fy\": %.9g, \"cx\": %.9g, \"cy\": %.9g, \"distortion\": ",
                     InQuotes(c.name).c_str(), look.width, look.height, look.wide ? "equidistant" : "plumb_bob", look.fx, look.fy, look.cx, look.cy) +
              Numbers(look.distortion.data(), look.distortion.size()) + "}";
    for (const char *kind : {"images", "labels", "instances", "depth"}) fs::create_directories(folder / kind / c.name);
    return c;
  }

  void Write(const Job &job) {
    const Snapshot &then = *job.then;
    const CameraLook &look = *job.look;
    const uint32_t width = look.width, height = look.height;
    const size_t count = size_t{width} * height;
    SetScene(then);
    std::unordered_map<rs_id, const rs_pose *> poses;
    for (const auto &p : then.poses) poses[p.id] = &p.pose;
    const auto at = poses.find(job.camera);
    if (at == poses.end() || job.rgb.size() != 3 * count) return;
    const rs_pose &eye = *at->second;
    const Vec3 origin{eye.p[0], eye.p[1], eye.p[2]};
    const auto rotation = RotationOf(eye.q);
    const std::array<double, 9> inverse{rotation[0], rotation[3], rotation[6], rotation[1], rotation[4], rotation[7], rotation[2], rotation[5], rotation[8]};
    const rs_id own = Top(job.camera);

    // Farther than this nothing is left of a thing in the picture but the colour of the fog: 2 % of its contrast.
    const double thick = then.environment.extinction, clear = thick > 0 ? 3.912 / thick : INFINITY;
    std::vector<uint32_t> shown(count);
    std::vector<uint16_t> depth(count);
    InParts(count, [&](size_t from, size_t to) {
      for (size_t i = from; i < to; ++i) {
        const auto &r = look.rays[i];
        if (r[0] == 0 && r[1] == 0 && r[2] == 0) continue;
        const double forwards = look.wide ? 1 : r[0];
        rs_id hit = 0;
        const double range = rays->Cast(origin, Rotate(rotation, {r[0], r[1], r[2]}), look.near / forwards, look.far / forwards, &hit);
        if (!std::isfinite(range)) continue;
        depth[i] = static_cast<uint16_t>(std::clamp(std::round(range * forwards * 256), 1.0, 65535.0));
        if (const auto t = thing_of.find(hit); range <= clear && t != thing_of.end() && things[t->second - 1].model != own) shown[i] = t->second;
      }
    }, 8);

    struct Seen {
      size_t area = 0;
      uint32_t left = UINT32_MAX, top = UINT32_MAX, right = 0, bottom = 0;
      uint16_t number = 0, nearest = UINT16_MAX;
    };
    std::map<uint32_t, Seen> seen;
    for (size_t i = 0; i < count; ++i) {
      if (!shown[i]) continue;
      Seen &s = seen[shown[i]];
      const auto x = static_cast<uint32_t>(i % width), y = static_cast<uint32_t>(i / width);
      ++s.area, s.left = std::min(s.left, x), s.right = std::max(s.right, x), s.top = std::min(s.top, y), s.bottom = std::max(s.bottom, y), s.nearest = std::min(s.nearest, depth[i]);
    }
    Camera &camera = CameraOf(job.camera, look);
    const std::string file = camera.name + "/" + Format("%06llu", static_cast<unsigned long long>(++camera.count));
    const uint64_t image = ++image_count;
    std::string yolo;
    uint16_t number = 0;
    for (auto &[id, s] : seen) {
      if (s.area < kFewest || number == UINT16_MAX) continue;
      s.number = ++number;
      const Thing &thing = things[id - 1];
      const size_t kind = ClassOf(thing.label, thing.kind);  // only what was seen gets a number
      const double w = s.right - s.left + 1, h = s.bottom - s.top + 1;
      yolo += Format("%zu %.6f %.6f %.6f %.6f\n", kind, (s.left + w / 2) / width, (s.top + h / 2) / height, w / width, h / height);
      // Run lengths down the columns, first of what it is not.
      std::string runs;
      size_t from = 0;  // where the current run began
      bool inside = false;
      const auto look_at = [&](size_t place, bool now) {
        if (now != inside) runs += std::to_string(place - from) + ",", from = place, inside = now;
      };
      for (size_t x = s.left; x <= s.right; ++x) {
        for (size_t y = s.top; y <= s.bottom; ++y) look_at(x * height + y, shown[y * width + x] == id);
        if (s.bottom + 1 < height) look_at(x * height + s.bottom + 1, false);
      }
      runs += std::to_string(count - from);
      std::string solid;
      if (const auto body = poses.find(thing.owner); body != poses.end()) {
        // A box along the axes of the thing.
        const auto r = RotationOf(body->second->q);
        const double *p = body->second->p;
        const std::array<double, 9> back{r[0], r[3], r[6], r[1], r[4], r[7], r[2], r[5], r[8]};
        Box3 box;
        for (const rs_id v : thing.visuals)
          for (const Vec3 &o : rays->Outline(v)) box.Add(Rotate(back, {o[0] - p[0], o[1] - p[1], o[2] - p[2]}));
        if (box.lo[0] <= box.hi[0]) {
          Vec3 middle = Rotate(r, {(box.lo[0] + box.hi[0]) / 2, (box.lo[1] + box.hi[1]) / 2, (box.lo[2] + box.hi[2]) / 2});
          for (int k = 0; k < 3; ++k) middle[k] += p[k] - eye.p[k];
          middle = Rotate(inverse, middle);
          const double size[3] = {box.hi[0] - box.lo[0], box.hi[1] - box.lo[1], box.hi[2] - box.lo[2]};
          const double *a = eye.q, *b = body->second->q;  // conjugate(a) * b
          const double turn[4] = {a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3], a[0] * b[1] - a[1] * b[0] - a[2] * b[3] + a[3] * b[2],
                                  a[0] * b[2] + a[1] * b[3] - a[2] * b[0] - a[3] * b[1], a[0] * b[3] - a[1] * b[2] + a[2] * b[1] - a[3] * b[0]};
          solid = ", \"center_3d\": " + Numbers(middle.data(), 3) + ", \"size_3d\": " + Numbers(size, 3) + ", \"rotation_3d\": " + Numbers(turn, 4);
        }
      }
      const auto entity = entities.find(thing.owner);
      if (annotation_count++) annotations += ",\n";
      annotations += Format("{\"id\": %llu, \"image_id\": %llu, \"category_id\": %d, \"bbox\": [%u, %u, %.0f, %.0f], \"area\": %zu, \"iscrowd\": 0",
          static_cast<unsigned long long>(annotation_count), static_cast<unsigned long long>(image), classes[kind].id, s.left, s.top, w, h, s.area) +
          Format(", \"contrast\": %.3g", std::exp(-thick * s.nearest / 256)) + Format(", \"instance\": %u, \"track_id\": %llu, \"name\": ", s.number, static_cast<unsigned long long>(thing.owner)) +
          InQuotes(entity == entities.end() ? "" : entity->second->name) + solid +
          Format(", \"segmentation\": {\"size\": [%u, %u], \"counts\": [", height, width) + runs + "]}}";
    }
    std::vector<uint16_t> instances(count);
    for (size_t i = 0; i < count; ++i)
      if (shown[i]) instances[i] = seen[shown[i]].number;

    WritePng(folder / "images" / (file + ".png"), width, height, job.rgb.data(), true);
    WritePng(folder / "instances" / (file + ".png"), width, height, instances.data(), false);
    WritePng(folder / "depth" / (file + ".png"), width, height, depth.data(), false);
    WriteText(folder / "labels" / (file + ".txt"), yolo);
    const double place[7] = {eye.p[0], eye.p[1], eye.p[2], eye.q[0], eye.q[1], eye.q[2], eye.q[3]};
    images += (image > 1 ? ",\n" : "") + Format("{\"id\": %llu, \"file_name\": ", static_cast<unsigned long long>(image)) + InQuotes("images/" + file + ".png") +
              Format(", \"width\": %u, \"height\": %u, \"camera\": ", width, height) + InQuotes(camera.name) + Format(", \"sim_time\": %.9g", then.sim_time_ns * 1e-9) +
              ", \"instances\": " + InQuotes("instances/" + file + ".png") + ", \"depth\": " + InQuotes("depth/" + file + ".png") + ", \"camera_pose\": " + Numbers(place, 7) + "}";
    if (std::chrono::steady_clock::now() - saved > std::chrono::seconds(1)) Save();
  }

  void Save() {
    std::string categories, names, about;
    for (size_t i = 0; i < classes.size(); ++i) {
      categories += (i ? ", " : "") + Format("{\"id\": %d, \"name\": ", classes[i].id) + InQuotes(classes[i].name) + "}";
      names += Format("  %zu: ", i) + InQuotes(classes[i].name) + "\n";
    }
    for (const auto &[id, c] : cameras) about += (about.empty() ? "" : ",\n") + c.about;
    if (!list) {
      list.reset(std::fopen((folder / "annotations.json").c_str(), "wb"));
      annotations = "{\"info\": {\"description\": " + InQuotes("robosim, world " + world) +
                    ", \"depth\": \"metres = value / 256; 0 where nothing is; along the axis of the camera, but along the ray for equidistant ones\", "
                    "\"poses\": \"x forwards, y left, z up; quaternions w, x, y, z; 3D boxes relative to the camera\"},\n\"annotations\": [" + annotations;
    }
    const std::string rest = "],\n\"images\": [" + images + "],\n\"cameras\": [" + about + "],\n\"categories\": [" + categories + "]}\n";
    const auto put = [&](const std::string &text) { return std::fwrite(text.data(), 1, text.size(), list.get()) == text.size(); };
    if (!list || std::fseek(list.get(), tail, SEEK_SET) || !put(annotations) || (tail = std::ftell(list.get())) < 0 || !put(rest) || std::fflush(list.get()))
      throw std::runtime_error("cannot write " + (folder / "annotations.json").string());
    annotations.clear();
    WriteText(folder / "data.yaml", "path: " + InQuotes(fs::absolute(folder).string()) + "\ntrain: images\nval: images\nnames:\n" + names);
    saved = std::chrono::steady_clock::now();
  }
};

Collector::Collector(const std::string &folder, double every, const std::string &world)
    : writer_(std::make_unique<Writer>()), every_(static_cast<int64_t>(std::max(0.0, every) * 1e9)) {
  if (folder.empty()) throw std::runtime_error("a folder is required");
  std::error_code error;
  if (fs::exists(folder, error) && !fs::is_empty(folder, error)) throw std::runtime_error(folder + " exists already and is not empty");
  fs::create_directories(folder);
  writer_->folder = folder, writer_->world = world;
  thread_ = std::thread([this] { Run(); });
}

Collector::~Collector() {
  {
    std::lock_guard lock(mutex_);
    stop_ = true;
  }
  changed_.notify_all();
  thread_.join();
}

void Collector::Saw(std::shared_ptr<const Snapshot> now) {
  std::lock_guard lock(mutex_);
  seen_ = std::move(now);
}

bool Collector::Wants(rs_id camera) {
  std::lock_guard lock(mutex_);
  if (!seen_) return false;
  const auto spec = std::find_if(seen_->scene->cameras.begin(), seen_->scene->cameras.end(), [&](const rs_camera &c) { return c.id == camera; });
  if (spec == seen_->scene->cameras.end() || !spec->color) return false;
  const int64_t now = seen_->sim_time_ns;
  // The grid of times, not the time since the last one, so that it keeps the pace.
  if (const auto last = last_.find(camera); last != last_.end() && now >= last->second && (every_ > 0 ? now / every_ <= last->second / every_ : now == last->second)) return false;
  last_[camera] = now;
  wanted_[{now, camera}] = seen_;
  while (wanted_.size() > 256) wanted_.erase(wanted_.begin());  // pictures that never came
  return true;
}

void Collector::Take(rs_id camera, int64_t time, std::vector<uint8_t> &&rgb, std::shared_ptr<const CameraLook> look) {
  std::unique_lock lock(mutex_);
  const auto at = wanted_.find({time, camera});
  if (at == wanted_.end() || rgb.empty() || !look) return;
  Job job{camera, std::move(at->second), std::move(rgb), std::move(look)};
  wanted_.erase(at);
  changed_.wait(lock, [&] { return jobs_.size() < kWaiting; });
  jobs_.push_back(std::move(job));
  changed_.notify_all();
}

uint64_t Collector::Count() const {
  std::lock_guard lock(mutex_);
  return count_;
}

void Collector::Run() {
  bool failed = false;
  const auto careful = [&](const auto &work) {
    try {
      work();
      return true;
    } catch (const std::exception &e) {
      if (!failed) std::fprintf(stderr, "[robosim] the training data: %s\n", e.what());
      failed = true;
      return false;
    }
  };
  std::unique_lock lock(mutex_);
  for (;;) {
    changed_.wait(lock, [&] { return stop_ || !jobs_.empty(); });
    if (jobs_.empty()) break;
    const Job job = std::move(jobs_.front());
    jobs_.pop_front();
    changed_.notify_all();
    lock.unlock();
    const bool done = careful([&] { writer_->Write(job); });
    lock.lock();
    count_ += done;
  }
  lock.unlock();
  careful([&] { writer_->Save(); });
}

}  // namespace robosim

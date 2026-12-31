#include "rays.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <limits>
#include <deque>
#include <filesystem>
#include <map>
#include <mutex>
#include <numeric>
#include <unordered_map>
#include <utility>

#include <gz/common/Image.hh>

#include "terrain.hpp"

namespace robosim {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kEndlessPlane = 20.0;  // metres; hosts draw such planes to the horizon

Vec3 Sub(const Vec3 &a, const Vec3 &b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vec3 Cross(const Vec3 &a, const Vec3 &b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
double Dot(const Vec3 &a, const Vec3 &b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }


double Pick(double a, double b, double tmin, double tmax) {
  if (a >= tmin && a < tmax) return a;
  if (b >= tmin && b < tmax) return b;
  return kInf;
}

}  // namespace

void Box3::Add(const Vec3 &p) {
  for (int k = 0; k < 3; ++k) lo[k] = std::min(lo[k], p[k]), hi[k] = std::max(hi[k], p[k]);
}
void Box3::Add(const Box3 &b) { Add(b.lo), Add(b.hi); }

void Bvh::Build(const std::vector<Box3> &items) {
  nodes_.clear();
  order_.resize(items.size());
  std::iota(order_.begin(), order_.end(), 0u);
  if (items.empty()) return;
  nodes_.reserve(items.size() * 2);
  Node root;
  root.count = static_cast<uint32_t>(items.size());
  for (const auto &b : items) root.box.Add(b);
  nodes_.push_back(root);
  Split(0, items, 0);
  nodes_.shrink_to_fit();
}

void Bvh::Split(uint32_t index, const std::vector<Box3> &items, int depth) {
  const uint32_t first = nodes_[index].first, count = nodes_[index].count;
  if (count <= 4 || depth > 48) return;
  const auto centre = [&](uint32_t i, int k) { return items[i].lo[k] + items[i].hi[k]; };
  Box3 centres;
  for (uint32_t i = first; i < first + count; ++i)
    centres.Add(Vec3{centre(order_[i], 0), centre(order_[i], 1), centre(order_[i], 2)});
  int axis = 0;
  for (int k = 1; k < 3; ++k)
    if (centres.hi[k] - centres.lo[k] > centres.hi[axis] - centres.lo[axis]) axis = k;
  const double lo = centres.lo[axis], width = centres.hi[axis] - lo;
  if (width <= 0) return;

  // Surface area heuristic over a few bins.
  constexpr int kBins = 12;
  Box3 boxes[kBins];
  uint32_t counts[kBins] = {};
  const auto bin = [&](uint32_t i) {
    return std::min(kBins - 1, static_cast<int>((centre(i, axis) - lo) / width * kBins));
  };
  for (uint32_t i = first; i < first + count; ++i) boxes[bin(order_[i])].Add(items[order_[i]]), ++counts[bin(order_[i])];
  const auto area = [](const Box3 &b) {
    const Vec3 s = Sub(b.hi, b.lo);
    return s[0] < 0 ? 0 : s[0] * s[1] + s[1] * s[2] + s[2] * s[0];
  };
  double best = kInf;
  int cut = 0;
  for (int c = 1; c < kBins; ++c) {
    Box3 left, right;
    uint32_t nl = 0, nr = 0;
    for (int b = 0; b < kBins; ++b)
      if (counts[b]) (b < c ? left : right).Add(boxes[b]), (b < c ? nl : nr) += counts[b];
    const double cost = area(left) * nl + area(right) * nr;
    if (nl && nr && cost < best) best = cost, cut = c;
  }
  if (best == kInf) return;
  const auto middle = std::partition(order_.begin() + first, order_.begin() + first + count,
                                     [&](uint32_t i) { return bin(i) < cut; });
  Node left, right;
  left.first = first;
  left.count = static_cast<uint32_t>(middle - (order_.begin() + first));
  right.first = first + left.count;
  right.count = count - left.count;
  for (Node *n : {&left, &right})
    for (uint32_t i = n->first; i < n->first + n->count; ++i) n->box.Add(items[order_[i]]);
  const auto child = static_cast<uint32_t>(nodes_.size());
  nodes_.push_back(left);
  nodes_.push_back(right);
  nodes_[index].first = child;
  nodes_[index].count = 0;
  Split(child, items, depth + 1);
  Split(child + 1, items, depth + 1);
}

struct TriangleMesh {
  // As in the file: a forest has some million triangles, and twice the digits would only take memory.
  std::vector<std::array<std::array<float, 3>, 3>> triangles;
  std::array<Vec3, 3> Triangle(size_t i) const {
    std::array<Vec3, 3> out;
    for (int c = 0; c < 3; ++c) std::copy(triangles[i][c].begin(), triangles[i][c].end(), out[c].begin());
    return out;
  }
  std::vector<std::array<float, 6>> uvs;
  struct Part {
    std::array<float, 3> diffuse;
    float metallic;
    std::string picture;
  };
  std::vector<Part> parts;
  std::vector<uint16_t> part;  // of each triangle
  Bvh bvh;
};

// The same rule as in the material M_Foliage.
std::atomic<double> g_season{0};
bool LeafIsThere(const rs_season &year, double leaf, double month) {
  if (!(month > 0)) month = 7;
  if (!(year.fall[1] > 0)) return true;
  if (month < year.out[0]) month += 12;  // January belongs to the last year
  if (month < 12 && month < year.out[0] + leaf * (year.out[1] - year.out[0])) return false;
  return leaf < year.late || month < year.fall[0] + leaf * (year.fall[1] - year.fall[0]);
}

struct Alpha {
  uint32_t width = 0, height = 0;
  std::vector<uint8_t> values;
  // Trees that lose their leaves: which leaf it is, and the twigs.
  std::vector<uint8_t> leaf, twig;
  rs_season year{};
  bool Solid(double u, double v) const {
    u -= std::floor(u), v -= std::floor(v);
    const auto x = std::min(static_cast<uint32_t>(u * width), width - 1), y = std::min(static_cast<uint32_t>(v * height), height - 1);
    const size_t at = size_t{y} * width + x;
    if (leaf.empty()) return values[at] >= 85;  // a third, as in the picture
    return twig[at] >= 85 || (values[at] >= 85 && LeafIsThere(year, leaf[at] / 255.0, g_season));
  }
};

namespace {
// NULL when the image has no holes.
std::shared_ptr<const Alpha> ReadAlpha(const std::string &file) {
  if (file.size() < 4 || file.substr(file.size() - 4) != ".png") return nullptr;
  static std::mutex mutex;
  static std::map<std::string, std::shared_ptr<const Alpha>> cache;
  std::lock_guard lock(mutex);
  const auto [at, fresh] = cache.try_emplace(file);
  if (!fresh) return at->second;
  const gz::common::Image image(file);
  if (!image.Valid() || image.PixelFormat() != gz::common::Image::RGBA_INT8) return nullptr;
  const auto data = image.Data();
  auto out = std::make_shared<Alpha>();
  out->width = image.Width(), out->height = image.Height();
  const size_t pitch = data.size() / std::max(1u, out->height);
  bool holes = false;
  for (uint32_t y = 0; y < out->height; ++y)
    for (uint32_t x = 0; x < out->width; ++x) {
      out->values.push_back(data[y * pitch + 4 * size_t{x} + 3]);
      holes |= out->values.back() < 85;
    }
  if (holes && rs_image_season(file.c_str(), &out->year)) {
    const gz::common::Image more(out->year.picture);
    if (more.Valid() && more.PixelFormat() == gz::common::Image::RGBA_INT8 && more.Width() == out->width && more.Height() == out->height) {
      const auto numbers = more.Data();
      const size_t line = numbers.size() / std::max(1u, out->height);
      for (uint32_t y = 0; y < out->height; ++y)
        for (uint32_t x = 0; x < out->width; ++x) out->leaf.push_back(numbers[y * line + 4 * size_t{x}]), out->twig.push_back(numbers[y * line + 4 * size_t{x} + 3]);
    }
  }
  if (holes) at->second = out;
  return at->second;
}

std::shared_ptr<const TriangleMesh> ReadMesh(const rs_visual &v, uint32_t frame = 0) {
  const std::string file = v.frames ? std::string(v.mesh) + ':' + std::to_string(frame) : v.mesh;
  static std::mutex mutex;
  static std::map<std::string, std::weak_ptr<const TriangleMesh>> cache;
  std::lock_guard lock(mutex);
  auto &known = cache[file + '|' + v.submesh + '|' + std::to_string(v.center_submesh)];
  if (auto mesh = known.lock()) return mesh;
  char err[256] = "";
  const rs_mesh *source = rs_mesh_load(file.c_str(), v.submesh, v.center_submesh, err, sizeof err);
  if (!source) {
    std::fprintf(stderr, "[robosim] rays pass through %s: %s\n", file.c_str(), err);
    return nullptr;
  }
  auto mesh = std::make_shared<TriangleMesh>();
  std::vector<Box3> boxes;
  size_t many = 0;
  for (size_t s = 0; s < source->submesh_count; ++s) many += source->submeshes[s].index_count / 3;
  mesh->triangles.reserve(many), mesh->uvs.reserve(many), mesh->part.reserve(many), boxes.reserve(many);
  for (size_t s = 0; s < source->submesh_count; ++s) {
    const rs_submesh &part = source->submeshes[s];
    mesh->parts.push_back({{part.diffuse[0], part.diffuse[1], part.diffuse[2]}, part.metallic, part.albedo_map});
    for (size_t i = 0; i + 2 < part.index_count; i += 3) {
      std::array<std::array<float, 3>, 3> t;
      std::array<float, 6> uv{};
      Box3 box;
      for (int c = 0; c < 3; ++c) {
        const float *p = part.positions + 3 * size_t{part.indices[i + c]};
        t[c] = {p[0], p[1], p[2]};
        box.Add(Vec3{p[0], p[1], p[2]});
        if (part.uvs) uv[2 * c] = part.uvs[2 * size_t{part.indices[i + c]}], uv[2 * c + 1] = part.uvs[2 * size_t{part.indices[i + c]} + 1];
      }
      mesh->triangles.push_back(t);
      mesh->uvs.push_back(uv);
      mesh->part.push_back(static_cast<uint16_t>(std::min<size_t>(s, 65535)));
      boxes.push_back(box);
    }
  }
  rs_mesh_free(source);
  mesh->bvh.Build(boxes);
  known = mesh;
  if (v.frames) {
    // Steps come again and again, so the last ones are kept; about 3 MB each for a person.
    static std::deque<std::shared_ptr<const TriangleMesh>> recent;
    recent.push_back(mesh);
    if (recent.size() > 120) recent.pop_front();
    if (cache.size() > 1000)
      for (auto e = cache.begin(); e != cache.end();) e = e->second.expired() ? cache.erase(e) : std::next(e);
  }
  return mesh;
}
}  // namespace

void SetSeason(double month) { g_season = month; }

std::array<double, 9> RotationOf(const double q[4]) {
  const double w = q[0], x = q[1], y = q[2], z = q[3];
  return {1 - 2 * (y * y + z * z), 2 * (x * y - w * z),     2 * (x * z + w * y),
          2 * (x * y + w * z),     1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
          2 * (x * z - w * y),     2 * (y * z + w * x),     1 - 2 * (x * x + y * y)};
}
Vec3 Rotate(const std::array<double, 9> &r, const Vec3 &v) {
  return {r[0] * v[0] + r[1] * v[1] + r[2] * v[2], r[3] * v[0] + r[4] * v[1] + r[5] * v[2],
          r[6] * v[0] + r[7] * v[1] + r[8] * v[2]};
}

// The parts of a plant lie side by side: ash_stem.obj, perhaps ash_upper.obj, and ash_crown.obj.
static bool IsWood(const std::string &mesh) {
  for (const std::string end : {"_stem.obj", "_upper.obj"})
    if (mesh.size() > end.size() && !mesh.compare(mesh.size() - end.size(), end.size(), end))
      return std::filesystem::exists(mesh.substr(0, mesh.size() - end.size()) + "_crown.obj");
  return false;
}

RayScene::RayScene(const std::vector<rs_visual> &visuals) : visuals_(visuals) {
  for (uint32_t i = 0; i < visuals_.size(); ++i) {
    const rs_visual &v = visuals_[i];
    Item item;
    item.visual = i;
    item.size = {v.size[0], v.size[1], v.size[2]};
    if (v.shape == RS_SHAPE_UNSUPPORTED) continue;
    if (v.shape == RS_SHAPE_HEIGHTMAP) {
      try {
        item.ground = ReadHeights(v);
        item.size = {item.ground->size[0], item.ground->size[1], 0};
      } catch (const std::exception &e) {
        std::fprintf(stderr, "[robosim] rays pass through the ground: %s\n", e.what());
        continue;
      }
    }
    if (v.shape == RS_SHAPE_MESH) {
      if (!(item.mesh = ReadMesh(v))) continue;
      item.alpha = ReadAlpha(v.albedo_map);
      std::vector<rs_instance> copies(rs_mesh_instances(v.mesh, nullptr, 0));
      if (!copies.empty()) {
        rs_mesh_instances(v.mesh, copies.data(), copies.size());
        item.copy = true;
        item.wood = IsWood(v.mesh);
        items_.reserve(items_.size() + copies.size());
        for (const auto &c : copies) {
          item.local = {c.x, c.y, c.z};
          item.yaw = c.yaw;
          item.number = static_cast<uint32_t>(&c - copies.data());
          for (int k = 0; k < 3; ++k) item.size[k] = v.size[k] * c.scale;
          items_.push_back(item);
        }
        continue;
      }
    }
    item.endless = v.shape == RS_SHAPE_PLANE && std::min(v.size[0], v.size[1]) >= kEndlessPlane;
    items_.push_back(std::move(item));
  }
  for (uint32_t i = 0; i < items_.size(); ++i) {
    if (!i || items_[i].visual != items_[i - 1].visual) groups_.push_back({i, 0, {}, false, false, 0});
    ++groups_.back().count;
  }
}

void RayScene::Move(const std::vector<rs_entity_pose> &poses) {
  std::unordered_map<rs_id, const rs_entity_pose *> at;
  for (const auto &p : poses) at[p.id] = &p;
  bool sort = false;
  for (Group &group : groups_) {
    const auto found = at.find(visuals_[items_[group.first].visual].id);
    const bool present = found != at.end();
    const rs_visual &visual = visuals_[items_[group.first].visual];
    const bool other = present && visual.frames && found->second->frame != group.frame && found->second->frame < visual.frames;
    if (other) {
      group.frame = found->second->frame;
      if (auto mesh = ReadMesh(visual, group.frame)) items_[group.first].mesh = mesh;
    }
    const bool moved = other || (present && !(std::equal(group.pose.p, group.pose.p + 3, found->second->pose.p) &&
                                              std::equal(group.pose.q, group.pose.q + 4, found->second->pose.q)));
    if (present != group.present) sort = true;
    else if (moved && !group.moves) sort = group.moves = true;
    group.present = present;
    if (!moved) continue;
    group.pose = found->second->pose;
    for (uint32_t i = group.first; i < group.first + group.count; ++i) Place(items_[i], group.pose);
  }
  if (sort) {
    endless_.clear();
    for (const Group &group : groups_)
      if (group.present && items_[group.first].endless) endless_.push_back(group.first);
    Collect(still_, false);
  }
  Collect(moving_, true);
}

void RayScene::Collect(Set &set, bool moving) const {
  set.items.clear();
  std::vector<Box3> boxes;
  for (const Group &group : groups_) {
    if (!group.present || group.moves != moving || items_[group.first].endless) continue;
    for (uint32_t i = group.first; i < group.first + group.count; ++i) set.items.push_back(i), boxes.push_back(items_[i].box);
  }
  set.bvh.Build(boxes);
}

void RayScene::Place(Item &item, const rs_pose &pose) const {
  item.position = {pose.p[0], pose.p[1], pose.p[2]};
  item.rotation = RotationOf(pose.q);
  if (item.copy) {
    const Vec3 p = Rotate(item.rotation, item.local);
    for (int k = 0; k < 3; ++k) item.position[k] += p[k];
    const auto r = item.rotation;
    const double c = std::cos(item.yaw), n = std::sin(item.yaw);
    for (int k = 0; k < 9; k += 3) item.rotation[k] = r[k] * c + r[k + 1] * n, item.rotation[k + 1] = r[k + 1] * c - r[k] * n;
  }
  if (item.endless) return;
  const auto &s = item.size;
  Box3 local;
  switch (visuals_[item.visual].shape) {
    case RS_SHAPE_BOX: local = {{-s[0] / 2, -s[1] / 2, -s[2] / 2}, {s[0] / 2, s[1] / 2, s[2] / 2}}; break;
    case RS_SHAPE_SPHERE: local = {{-s[0], -s[0], -s[0]}, {s[0], s[0], s[0]}}; break;
    case RS_SHAPE_CYLINDER: local = {{-s[0], -s[0], -s[1] / 2}, {s[0], s[0], s[1] / 2}}; break;
    case RS_SHAPE_PLANE: local = {{-s[0] / 2, -s[1] / 2, 0}, {s[0] / 2, s[1] / 2, 0}}; break;
    case RS_SHAPE_HEIGHTMAP: {
      const double *at0 = visuals_[item.visual].offset;
      local = {{at0[0] - s[0] / 2, at0[1] - s[1] / 2, at0[2] + item.ground->lowest},
               {at0[0] + s[0] / 2, at0[1] + s[1] / 2, at0[2] + item.ground->highest}};
      break;
    }
    default: {
      const Box3 b = item.mesh->bvh.Bounds();
      local.Add(Vec3{b.lo[0] * s[0], b.lo[1] * s[1], b.lo[2] * s[2]});
      local.Add(Vec3{b.hi[0] * s[0], b.hi[1] * s[1], b.hi[2] * s[2]});
    }
  }
  Box3 &world = item.box = {};
  for (int c = 0; c < 8; ++c) {
    const Vec3 corner = Rotate(item.rotation, {c & 1 ? local.hi[0] : local.lo[0], c & 2 ? local.hi[1] : local.lo[1],
                                               c & 4 ? local.hi[2] : local.lo[2]});
    world.Add(Vec3{corner[0] + item.position[0], corner[1] + item.position[1], corner[2] + item.position[2]});
  }
}

// The colours of a visual: numbers and small copies of its pictures.
struct Swatches {
  struct Level {
    uint32_t width = 0, height = 0;
    std::vector<std::array<float, 3>> pixels;  // linear
  };
  std::vector<Level> levels;  // each half as large as the one before
  std::array<float, 3> Pixel(double u, double v) const { return Smooth(levels[0], u, v); }
  // `texels`: how many of the finest pixels one of the camera covers.
  std::array<float, 3> At(double u, double v, double texels) const {
    const auto level = static_cast<size_t>(std::clamp(std::log2(std::max(texels, 1.0)) + 0.5, 0.0, static_cast<double>(levels.size() - 1)));
    return Smooth(levels[level], u, v);
  }
  static std::array<float, 3> Smooth(const Level &l, double u, double v) {
    u = (u - std::floor(u)) * l.width - 0.5, v = (v - std::floor(v)) * l.height - 0.5;
    const double x = std::floor(u), y = std::floor(v);
    const auto a = static_cast<float>(u - x), b = static_cast<float>(v - y);
    const auto at = [&](double i, double j) -> const std::array<float, 3> & {
      const auto wrap = [](double k, uint32_t size) { return k < 0 ? size - 1 : std::min(static_cast<uint32_t>(k), size) % size; };
      return l.pixels[size_t{wrap(j, l.height)} * l.width + wrap(i, l.width)];
    };
    const auto &p = at(x, y), &q = at(x + 1, y), &r = at(x, y + 1), &s = at(x + 1, y + 1);
    std::array<float, 3> out;
    for (int c = 0; c < 3; ++c) out[c] = (p[c] * (1 - a) + q[c] * a) * (1 - b) + (r[c] * (1 - a) + s[c] * a) * b;
    return out;
  }
};
struct Paint {
  struct Part {
    std::array<float, 3> diffuse{1, 1, 1};
    float metallic = 0;
    std::shared_ptr<const Swatches> picture;
  };
  std::vector<Part> parts;  // of a mesh with its own materials; else one
  struct Layer {
    std::shared_ptr<const Swatches> picture;
    double size, from, fade, slope;
  };
  std::vector<Layer> layers;  // of the ground
  std::shared_ptr<const Swatches> photo;
};

namespace {
float Linear(double srgb) { return static_cast<float>(srgb <= 0.04045 ? srgb / 12.92 : std::pow((srgb + 0.055) / 1.055, 2.4)); }

std::shared_ptr<const Swatches> ReadSwatches(const std::string &file, uint32_t most = 512) {
  if (file.empty()) return nullptr;
  static std::mutex mutex;
  static std::map<std::string, std::shared_ptr<const Swatches>> cache;
  std::lock_guard lock(mutex);
  const auto [at, fresh] = cache.try_emplace(file);
  if (!fresh) return at->second;
  const gz::common::Image image(file);
  if (!image.Valid()) return nullptr;
  const auto data = image.RGBData();
  const uint32_t w = image.Width(), h = image.Height();
  if (!w || !h || data.size() < size_t{3} * w * h) return nullptr;
  float table[256];
  for (int i = 0; i < 256; ++i) table[i] = Linear(i / 255.0);
  auto out = std::make_shared<Swatches>();
  // Each small pixel is the mean of a few of the many below it.
  Swatches::Level first;
  first.width = std::min(w, most), first.height = std::min(h, most);
  for (uint32_t y = 0; y < first.height; ++y)
    for (uint32_t x = 0; x < first.width; ++x) {
      std::array<float, 3> sum{};
      for (int k = 0; k < 4; ++k) {
        const size_t from = 3 * ((uint64_t{2 * y + k / 2} * h / (2 * first.height)) * w + uint64_t{2 * x + k % 2} * w / (2 * first.width));
        for (int c = 0; c < 3; ++c) sum[c] += table[data[from + c]] / 4;
      }
      first.pixels.push_back(sum);
    }
  out->levels.push_back(std::move(first));
  while (std::min(out->levels.back().width, out->levels.back().height) >= 2) {
    const auto &big = out->levels.back();
    Swatches::Level next;
    next.width = big.width / 2, next.height = big.height / 2;
    for (uint32_t y = 0; y < next.height; ++y)
      for (uint32_t x = 0; x < next.width; ++x) {
        std::array<float, 3> sum{};
        for (int k = 0; k < 4; ++k)
          for (int c = 0; c < 3; ++c) sum[c] += big.pixels[size_t{2 * y + k / 2} * big.width + 2 * x + k % 2][c] / 4;
        next.pixels.push_back(sum);
      }
    out->levels.push_back(std::move(next));
  }
  return at->second = out;
}
}  // namespace

double RayScene::PictureAt(const std::string &file, double u, double v) const {
  thread_local std::pair<std::string, std::shared_ptr<const Swatches>> last;
  if (last.first != file) last = {file, ReadSwatches(file)};
  if (!last.second) return 0.5;
  const double linear = last.second->Pixel(u, v)[0];
  return linear <= 0.0031308 ? 12.92 * linear : 1.055 * std::pow(linear, 1 / 2.4) - 0.055;
}

void RayScene::ReadColours(const std::map<rs_id, GroundLook> &grounds) const {
  if (paints_.size() == visuals_.size()) return;
  paints_.assign(visuals_.size(), nullptr);
  for (const Group &group : groups_) {
    const Item &item = items_[group.first];
    const rs_visual &v = visuals_[item.visual];
    auto paint = std::make_shared<Paint>();
    if (v.shape == RS_SHAPE_HEIGHTMAP) {
      if (const auto look = grounds.find(v.id); look != grounds.end()) {
        for (const auto &l : look->second.layers) paint->layers.push_back({ReadSwatches(l.diffuse), std::max(l.size, 0.01), l.min_height, l.fade, l.slope});
        paint->photo = ReadSwatches(look->second.photo, 4096);
      }
      paint->parts.push_back({{0.2f, 0.2f, 0.2f}, 0, nullptr});
    } else if (item.mesh && !v.has_material) {
      for (const auto &p : item.mesh->parts) paint->parts.push_back({{Linear(p.diffuse[0]), Linear(p.diffuse[1]), Linear(p.diffuse[2])}, p.metallic, ReadSwatches(p.picture)});
    } else if (v.has_material) {
      Paint::Part p{{Linear(v.diffuse[0]), Linear(v.diffuse[1]), Linear(v.diffuse[2])}, v.metallic, ReadSwatches(v.albedo_map)};
      if (const auto metal = ReadSwatches(v.metalness_map)) {
        double sum = 0;
        for (const auto &one : metal->levels.back().pixels) sum += one[0];
        p.metallic = static_cast<float>(sum / static_cast<double>(metal->levels.back().pixels.size()));
      }
      paint->parts.push_back(p);
    } else paint->parts.push_back({{0.4f, 0.4f, 0.4f}, 0, nullptr});
    paints_[item.visual] = paint;
  }
}

void RayScene::Describe(const Item &item, const Vec3 &at, const Spot &spot, double pixel, Surface &out) const {
  const auto &r = item.rotation;
  const std::array<double, 9> inverse{r[0], r[3], r[6], r[1], r[4], r[7], r[2], r[5], r[8]};
  const Vec3 p = Rotate(inverse, Sub(at, item.position));
  const auto &s = item.size;
  Vec3 n{0, 0, 1};
  const Paint *paint = item.visual < paints_.size() ? paints_[item.visual].get() : nullptr;
  size_t part = 0;
  double fine = 1 / std::max(s[0], 1e-3);  // pictures for each metre
  out.u = out.v = 0;
  switch (visuals_[item.visual].shape) {
    case RS_SHAPE_BOX: {
      int k = 0;
      for (int i = 1; i < 3; ++i)
        if (s[i] / 2 - std::fabs(p[i]) < s[k] / 2 - std::fabs(p[k])) k = i;
      n = {0, 0, 0}, n[k] = p[k] > 0 ? 1 : -1;
      const int a = k == 0 ? 1 : 0, b = k == 2 ? 1 : 2;
      out.u = p[a] / s[a] + 0.5, out.v = 0.5 - p[b] / s[b];
      break;
    }
    case RS_SHAPE_SPHERE:
      n = p, out.u = std::atan2(p[1], p[0]) / (2 * M_PI) + 0.5, out.v = std::acos(std::clamp(p[2] / s[0], -1.0, 1.0)) / M_PI;
      break;
    case RS_SHAPE_CYLINDER:
      if (s[1] / 2 - std::fabs(p[2]) < s[0] - std::hypot(p[0], p[1])) n = {0, 0, p[2]}, out.u = p[0] / s[0] / 2 + 0.5, out.v = 0.5 - p[1] / s[0] / 2;
      else n = {p[0], p[1], 0}, out.u = std::atan2(p[1], p[0]) / (2 * M_PI) + 0.5, out.v = 0.5 - p[2] / s[1];
      break;
    case RS_SHAPE_PLANE: out.u = p[0] / s[0] + 0.5, out.v = 0.5 - p[1] / s[1]; break;
    case RS_SHAPE_HEIGHTMAP: {
      const Heights &h = *item.ground;
      const double *offset = visuals_[item.visual].offset;
      const double cx = s[0] / (h.columns - 1), cy = s[1] / (h.rows - 1);
      const double x = (p[0] - offset[0] + s[0] / 2) / cx, y = (p[1] - offset[1] + s[1] / 2) / cy;
      const auto i = static_cast<uint32_t>(std::clamp(x, 0.0, h.columns - 1.001)), j = static_cast<uint32_t>(std::clamp(y, 0.0, h.rows - 1.001));
      const double u = x - i, v = y - j;
      const double z00 = h.At(i, j), z10 = h.At(i + 1, j), z01 = h.At(i, j + 1), z11 = h.At(i + 1, j + 1);
      // Even over the cell, so that the triangles are not seen.
      const double gx = ((z10 - z00) * (1 - v) + (z11 - z01) * v) / cx, gy = ((z01 - z00) * (1 - u) + (z11 - z10) * u) / cy;
      n = {-gx, -gy, 1};
      out.u = x / (h.columns - 1), out.v = 1 - y / (h.rows - 1);
      out.metallic = 0, out.colour = {0.2f, 0.2f, 0.2f};
      if (paint && paint->photo) out.colour = paint->photo->At(out.u, out.v, pixel / s[0] * paint->photo->levels[0].width);
      else if (paint) {
        const double steep = std::atan(std::hypot(gx, gy)) * 180 / M_PI;
        bool first = true;
        for (const auto &layer : paint->layers) {
          const double above = layer.slope > 0 ? (steep - layer.slope) / 5 + 0.5 : first ? 1 : (p[2] - offset[2] - layer.from) / std::max(layer.fade, 0.01);
          const auto share = static_cast<float>(first ? 1 : std::clamp(above, 0.0, 1.0));
          first = false;
          if (share <= 0 || !layer.picture) continue;
          const auto c = layer.picture->At(p[0] / layer.size, p[1] / layer.size, pixel / layer.size * layer.picture->levels[0].width);
          for (int k = 0; k < 3; ++k) out.colour[k] += share * (c[k] - out.colour[k]);
        }
      }
      break;
    }
    default: {
      const auto t = item.mesh->Triangle(spot.triangle);
      Vec3 e1 = Sub(t[1], t[0]), e2 = Sub(t[2], t[0]);
      for (int k = 0; k < 3; ++k) e1[k] *= s[k], e2[k] *= s[k];
      n = Cross(e1, e2);
      const auto &uv = item.mesh->uvs[spot.triangle];
      out.u = uv[0] + spot.u * (uv[2] - uv[0]) + spot.v * (uv[4] - uv[0]), out.v = uv[1] + spot.u * (uv[3] - uv[1]) + spot.v * (uv[5] - uv[1]);
      part = item.mesh->part[spot.triangle];
      const double area = std::sqrt(Dot(n, n)), painted = std::fabs((uv[2] - uv[0]) * (uv[5] - uv[1]) - (uv[4] - uv[0]) * (uv[3] - uv[1]));
      fine = area > 0 ? std::sqrt(painted / area) : 0;
    }
  }
  if (paint && visuals_[item.visual].shape != RS_SHAPE_HEIGHTMAP && !paint->parts.empty()) {
    const auto &own = paint->parts[std::min(part, paint->parts.size() - 1)];
    out.colour = own.diffuse, out.metallic = own.metallic;
    if (own.picture) {
      const auto c = own.picture->At(out.u, out.v, pixel * fine * own.picture->levels[0].width);
      for (int k = 0; k < 3; ++k) out.colour[k] *= c[k];
    }
  }
  const double length = std::sqrt(Dot(n, n));
  if (length > 0)
    for (double &v : n) v /= length;
  out.normal = Rotate(r, n);
}

bool RayScene::Blocked(const Vec3 &o, const Vec3 &d, double tmax) const {
  for (uint32_t i : endless_)
    if (CastItem(items_[i], o, d, 0, tmax) < tmax) return true;
  bool met = false;
  for (const Set *set : {&moving_, &still_}) {
    set->bvh.Cast(o, d, 0, tmax, [&](uint32_t i, double t) {
      if (met) return -kInf;
      met = CastItem(items_[set->items[i]], o, d, 0, tmax, nullptr, true) < tmax;
      return met ? -kInf : t;
    });
    if (met) return true;
  }
  return false;
}

bool RayScene::Look(const Vec3 &o, const Vec3 &d, double tmin, double tmax, double pixel, Surface &out) const {
  const Item *last = nullptr;
  Spot spot;
  const auto nearer = [&](const Item &item, double limit) {
    Spot here;
    const double t = CastItem(item, o, d, tmin, limit, &here);
    if (t >= limit) return limit;
    last = &item, spot = here;
    return t;
  };
  double best = tmax;
  for (const Set *set : {&still_, &moving_})
    best = set->bvh.Cast(o, d, tmin, best, [&](uint32_t i, double t) { return nearer(items_[set->items[i]], t); });
  for (uint32_t i : endless_) best = nearer(items_[i], best);
  out.visual = 0, out.range = kInf;
  if (!last) return false;
  out.visual = visuals_[last->visual].id, out.range = best;
  Describe(*last, {o[0] + best * d[0], o[1] + best * d[1], o[2] + best * d[2]}, spot, pixel * best, out);
  if (Dot(out.normal, d) > 0)
    for (double &v : out.normal) v = -v;
  return true;
}

double RayScene::Cast(const Vec3 &o, const Vec3 &d, double tmin, double tmax, rs_id *hit, bool leaves, double *facing,
                      uint32_t *copy) const {
  const Item *last = nullptr;
  const auto nearer = [&](const Item &item, double limit) {
    if ((item.alpha || item.wood) && !leaves) return limit;
    const double t = CastItem(item, o, d, tmin, limit);
    if (t >= limit) return limit;
    if (hit) *hit = visuals_[item.visual].id;
    if (copy) *copy = item.number;
    last = &item;
    return t;
  };
  double best = tmax;
  for (const Set *set : {&still_, &moving_})
    best = set->bvh.Cast(o, d, tmin, best, [&](uint32_t i, double t) { return nearer(items_[set->items[i]], t); });
  for (uint32_t i : endless_) best = nearer(items_[i], best);
  if (facing) {
    *facing = 0;
    if (last) {
      // Two more rays close by, at the same shape, tell how the surface lies.
      const auto cross = [](const Vec3 &a, const Vec3 &b) { return Vec3{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; };
      const auto beside = [&](const Vec3 &to, Vec3 &way) {
        const double scale = 2e-4 / std::sqrt(Dot(to, to));
        for (int k = 0; k < 3; ++k) way[k] = d[k] + scale * to[k];
        const double length = std::sqrt(Dot(way, way));
        for (double &v : way) v /= length;
        const double t = CastItem(*last, o, way, tmin, 2 * tmax);
        for (int k = 0; k < 3; ++k) way[k] = way[k] * t - d[k] * best;
        return std::isfinite(t);
      };
      const Vec3 right = cross(d, std::fabs(d[2]) < 0.9 ? Vec3{0, 0, 1} : Vec3{1, 0, 0});
      Vec3 a, b;
      if (beside(right, a) && beside(cross(d, right), b)) {
        const Vec3 normal = cross(a, b);
        const double length = std::sqrt(Dot(normal, normal));
        if (length > 0) *facing = std::fabs(Dot(normal, d)) / length;
      }
    }
  }
  return best < tmax ? best : kInf;
}

Box3 RayScene::Bounds(rs_id visual) const {
  Box3 all;
  for (const Group &group : groups_) {
    if (!group.count || !group.present || visuals_[items_[group.first].visual].id != visual || items_[group.first].endless) continue;
    for (uint32_t i = group.first; i < group.first + group.count; ++i) all.Add(items_[i].box);
  }
  return all;
}

std::vector<Vec3> RayScene::Outline(rs_id visual) const {
  std::vector<Vec3> out;
  for (const Group &group : groups_) {
    if (!group.present || visuals_[items_[group.first].visual].id != visual || items_[group.first].endless) continue;
    for (uint32_t i = group.first; i < group.first + group.count; ++i) {
      const Item &item = items_[i];
      const auto &s = item.size;
      const auto add = [&](double x, double y, double z) {
        const Vec3 p = Rotate(item.rotation, {x, y, z});
        out.push_back({p[0] + item.position[0], p[1] + item.position[1], p[2] + item.position[2]});
      };
      constexpr int kRound = 32;
      switch (visuals_[item.visual].shape) {
        case RS_SHAPE_HEIGHTMAP: break;
        case RS_SHAPE_BOX:
        case RS_SHAPE_PLANE: {
          const double z = visuals_[item.visual].shape == RS_SHAPE_BOX ? s[2] / 2 : 0;
          for (int c = 0; c < 8; ++c) add(c & 1 ? s[0] / 2 : -s[0] / 2, c & 2 ? s[1] / 2 : -s[1] / 2, c & 4 ? z : -z);
          break;
        }
        case RS_SHAPE_CYLINDER:
          for (int a = 0; a < kRound; ++a)
            for (const double z : {-s[1] / 2, s[1] / 2}) add(s[0] * std::cos(2 * M_PI * a / kRound), s[0] * std::sin(2 * M_PI * a / kRound), z);
          break;
        case RS_SHAPE_SPHERE:
          for (int b = 0; b <= kRound / 2; ++b)
            for (int a = 0; a < kRound; ++a) {
              const double up = M_PI * (static_cast<double>(b) / (kRound / 2) - 0.5), turn = 2 * M_PI * a / kRound;
              add(s[0] * std::cos(up) * std::cos(turn), s[0] * std::cos(up) * std::sin(turn), s[0] * std::sin(up));
            }
          break;
        default:
          for (const auto &t : item.mesh->triangles)
            for (const auto &p : t) add(p[0] * s[0], p[1] * s[1], p[2] * s[2]);
      }
    }
  }
  return out;
}

namespace {
// Walks from cell to cell of the grid; o is relative to the middle of the ground.
double CastGround(const Heights &h, const Vec3 &size, Vec3 o, const Vec3 &d, double tmin, double tmax) {
  double near = tmin, far = tmax;
  if (!Clip({-size[0] / 2, -size[1] / 2, h.lowest - 1e-3}, {size[0] / 2, size[1] / 2, h.highest + 1e-3}, o, d, near, far)) return kInf;
  const double cell[2] = {size[0] / (h.columns - 1), size[1] / (h.rows - 1)};
  const int64_t last[2] = {int64_t{h.columns} - 2, int64_t{h.rows} - 2};
  int64_t at[2];
  int step[2];
  double next[2], across[2];
  const auto aim = [&] {
    for (int k = 0; k < 2; ++k) next[k] = d[k] != 0 ? (static_cast<double>(at[k] + (d[k] > 0)) * cell[k] - o[k]) / d[k] : kInf;
  };
  for (int k = 0; k < 2; ++k) {
    o[k] += size[k] / 2;
    at[k] = std::clamp(static_cast<int64_t>(std::floor((o[k] + near * d[k]) / cell[k])), int64_t{0}, last[k]);
    step[k] = d[k] > 0 ? 1 : -1;
    across[k] = d[k] != 0 ? cell[k] / std::fabs(d[k]) : kInf;
  }
  aim();
  constexpr int64_t kBlock = Heights::kBlock;
  int64_t block[2] = {-1, -1};
  double entry = near;
  while (true) {
    if (at[0] / kBlock != block[0] || at[1] / kBlock != block[1]) {
      block[0] = at[0] / kBlock, block[1] = at[1] / kBlock;
      double leave[2];
      for (int k = 0; k < 2; ++k) {
        const int64_t edge = d[k] > 0 ? std::min((block[k] + 1) * kBlock, last[k] + 1) : block[k] * kBlock;
        leave[k] = d[k] != 0 ? (static_cast<double>(edge) * cell[k] - o[k]) / d[k] : kInf;
      }
      const int k = leave[0] < leave[1] ? 0 : 1;
      const double out = std::min(leave[k], far);
      if (std::min(o[2] + entry * d[2], o[2] + out * d[2]) > h.tops[static_cast<size_t>(block[1]) * h.blocks + static_cast<size_t>(block[0])] + 1e-6) {
        if (leave[k] > far) return kInf;
        const int m = 1 - k;
        at[k] = d[k] > 0 ? (block[k] + 1) * kBlock : block[k] * kBlock - 1;
        if (at[k] < 0 || at[k] > last[k]) return kInf;
        at[m] = std::clamp(static_cast<int64_t>(std::floor((o[m] + out * d[m]) / cell[m])), block[m] * kBlock, std::min((block[m] + 1) * kBlock - 1, last[m]));
        entry = out, aim();
        continue;
      }
    }
    const double x = static_cast<double>(at[0]) * cell[0], y = static_cast<double>(at[1]) * cell[1];
    const auto i = static_cast<uint32_t>(at[0]), j = static_cast<uint32_t>(at[1]);
    const double z00 = h.At(i, j), z10 = h.At(i + 1, j), z01 = h.At(i, j + 1), z11 = h.At(i + 1, j + 1);
    double best = kInf;
    for (int half = 0; half < 2; ++half) {
      // Heights over the plane of this half of the cell, in cell units.
      const double u0 = (o[0] - x) / cell[0], v0 = (o[1] - y) / cell[1], du = d[0] / cell[0], dv = d[1] / cell[1];
      // Half 0 has the corner (1, 0), half 1 the corner (0, 1).
      const double base = z00, gu = half ? z11 - z01 : z10 - z00, gv = half ? z01 - z00 : z11 - z10;
      const double fall = d[2] - gu * du - gv * dv;
      if (fall == 0) continue;
      const double t = (base + gu * u0 + gv * v0 - o[2]) / fall, u = u0 + t * du, v = v0 + t * dv;
      constexpr double e = 1e-9;
      if (t < tmin || t >= std::min(best, tmax) || u < -e || v < -e || u > 1 + e || v > 1 + e) continue;
      if (half ? v >= u - e : u >= v - e) best = t;
    }
    if (best < kInf) return best;
    const int k = next[0] < next[1] ? 0 : 1;
    if (next[k] > far) return kInf;
    entry = next[k];
    at[k] += step[k];
    if (at[k] < 0 || at[k] > last[k]) return kInf;
    next[k] += across[k];
  }
}
}  // namespace

double RayScene::CastItem(const Item &item, const Vec3 &origin, const Vec3 &dir, double tmin, double tmax, Spot *spot, bool any) const {
  // Into the frame of the shape; distances along the ray stay the same.
  const auto &r = item.rotation;
  const std::array<double, 9> inverse{r[0], r[3], r[6], r[1], r[4], r[7], r[2], r[5], r[8]};
  Vec3 o = Rotate(inverse, Sub(origin, item.position)), d = Rotate(inverse, dir);
  const auto &s = item.size;
  switch (visuals_[item.visual].shape) {
    case RS_SHAPE_BOX: {
      double near = -kInf, far = kInf;
      if (!Clip({-s[0] / 2, -s[1] / 2, -s[2] / 2}, {s[0] / 2, s[1] / 2, s[2] / 2}, o, d, near, far)) return kInf;
      return Pick(near, far, tmin, tmax);
    }
    case RS_SHAPE_SPHERE: {
      const double b = Dot(o, d), q = b * b - Dot(o, o) + s[0] * s[0];
      if (q < 0) return kInf;
      return Pick(-b - std::sqrt(q), -b + std::sqrt(q), tmin, tmax);
    }
    case RS_SHAPE_CYLINDER: {
      double near = -kInf, far = kInf;
      if (d[2] == 0) {
        if (std::fabs(o[2]) > s[1] / 2) return kInf;
      } else {
        near = (-s[1] / 2 - o[2]) / d[2], far = (s[1] / 2 - o[2]) / d[2];
        if (near > far) std::swap(near, far);
      }
      const double a = d[0] * d[0] + d[1] * d[1], b = o[0] * d[0] + o[1] * d[1];
      const double c = o[0] * o[0] + o[1] * o[1] - s[0] * s[0];
      if (a < 1e-18) {
        if (c > 0) return kInf;
      } else {
        const double q = b * b - a * c;
        if (q < 0) return kInf;
        near = std::max(near, (-b - std::sqrt(q)) / a), far = std::min(far, (-b + std::sqrt(q)) / a);
      }
      return near > far ? kInf : Pick(near, far, tmin, tmax);
    }
    case RS_SHAPE_PLANE: {
      if (d[2] == 0) return kInf;
      const double t = -o[2] / d[2];
      if (t < tmin || t >= tmax) return kInf;
      if (!item.endless && (std::fabs(o[0] + t * d[0]) > s[0] / 2 || std::fabs(o[1] + t * d[1]) > s[1] / 2)) return kInf;
      return t;
    }
    case RS_SHAPE_HEIGHTMAP: {
      const double *offset = visuals_[item.visual].offset;
      for (int k = 0; k < 3; ++k) o[k] -= offset[k];
      return CastGround(*item.ground, s, o, d, tmin, tmax);
    }
    default: break;
  }
  for (int k = 0; k < 3; ++k) {
    if (s[k] == 0) return kInf;
    o[k] /= s[k], d[k] /= s[k];
  }
  bool met = false;
  const double t = item.mesh->bvh.Cast(o, d, tmin, tmax, [&](uint32_t i, double limit) {
    const auto tri = item.mesh->Triangle(i);
    const Vec3 e1 = Sub(tri[1], tri[0]), e2 = Sub(tri[2], tri[0]), p = Cross(d, e2);
    const double det = Dot(e1, p);
    if (det == 0) return limit;
    const Vec3 from = Sub(o, tri[0]), q = Cross(from, e1);
    const double u = Dot(from, p) / det, v = Dot(d, q) / det, hit = Dot(e2, q) / det;
    if (!(u >= 0 && v >= 0 && u + v <= 1 && hit >= tmin && hit < limit)) return limit;
    if (item.alpha) {
      const auto &uv = item.mesh->uvs[i];
      if (!item.alpha->Solid(uv[0] + u * (uv[2] - uv[0]) + v * (uv[4] - uv[0]), uv[1] + u * (uv[3] - uv[1]) + v * (uv[5] - uv[1]))) return limit;
    }
    if (spot) *spot = {i, u, v};
    met = true;
    return any ? -kInf : hit;  // nothing is nearer than that, so the search ends
  });
  if (any) return met ? tmin : kInf;
  return t < tmax ? t : kInf;
}

}  // namespace robosim

#include "map.hpp"

#include <cmath>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "rays.hpp"
#include "words.hpp"

namespace robosim {

namespace {
std::pair<double, double> Two(const Word &w, char between) {
  std::string text = w.text;
  const size_t at = text.find(between);
  if (at == std::string::npos) throw std::runtime_error("map: " + w.key + " is two numbers, such as 10" + between + "20");
  return {Word{w.key, text.substr(0, at)}.Number(), Word{w.key, text.substr(at + 1)}.Number()};
}
}  // namespace

std::string WriteMap(const Snapshot &now, const std::string &text) {
  double cell = 0.05, low = 0.1, high = 0.6, wide = 0, deep = 0;
  std::pair<double, double> centre{0, 0}, from{0, 0};
  bool all = false, begun = false;
  std::string to;
  for (const Word &w : Words(text)) {
    if (w.key == "to") to = w.text;
    else if (w.key == "resolution") cell = w.Number(0.005, 5);
    else if (w.key == "size") std::tie(wide, deep) = Two(w, 'x');
    else if (w.key == "centre" || w.key == "center") centre = Two(w, ',');
    else if (w.key == "from") from = Two(w, ','), begun = true;
    else if (w.key == "low") low = w.Number();
    else if (w.key == "high") high = w.Number();
    else if (w.key == "all") all = w.Yes();
    else throw std::runtime_error("map: there is no " + w.key + "; there are to size centre resolution low high from all");
  }
  if (to.empty()) return "map: to=FILE.yaml size=60x40 centre=0,0 resolution=0.05 low=0.1 high=0.6 from=0,0 all=no";
  if (!begun) from = centre;
  if (high <= low) throw std::runtime_error("map: high has to be above low");
  if (to.rfind("~/", 0) == 0)
    if (const char *home = std::getenv("HOME")) to = home + to.substr(1);
  std::filesystem::path file(to);
  if (file.extension() == ".pgm" || file.extension() == ".yaml") file.replace_extension();
  const std::string plan = file.string() + ".yaml", picture = file.string() + ".pgm";
  if (std::filesystem::exists(plan) || std::filesystem::exists(picture)) throw std::runtime_error("map: " + file.string() + " exists already");

  std::vector<rs_visual> visuals;
  for (const auto &v : now.scene->visuals)
    if (v.still || all) visuals.push_back(v);
  RayScene scene(visuals);
  scene.Move(now.poses);
  if (wide == 0) {  // as far as there are things that stand on the ground
    Box3 box;
    for (const auto &v : visuals) {
      const Box3 b = v.shape == RS_SHAPE_HEIGHTMAP ? Box3{} : scene.Bounds(v.id);
      if (b.lo[0] <= b.hi[0] && b.hi[2] > low && b.lo[2] < high && b.hi[0] - b.lo[0] < 300 && b.hi[1] - b.lo[1] < 300) box.Add(b);
    }
    if (box.lo[0] > box.hi[0]) throw std::runtime_error("map: nothing stands here; give a size=WIDTHxDEPTH in metres");
    wide = box.hi[0] - box.lo[0] + 2, deep = box.hi[1] - box.lo[1] + 2;
    centre = {(box.lo[0] + box.hi[0]) / 2, (box.lo[1] + box.hi[1]) / 2};
    if (!begun) from = centre;
  }
  if (!(wide > 0 && deep > 0) || wide / cell * (deep / cell) > 1e8) throw std::runtime_error("map: this would be too large; take a smaller size or a coarser resolution");
  const int columns = std::max(1, static_cast<int>(std::ceil(wide / cell - 1e-9))), rows = std::max(1, static_cast<int>(std::ceil(deep / cell - 1e-9)));
  const double left = centre.first - columns * cell / 2, bottom = centre.second - rows * cell / 2;
  constexpr uint8_t kUnknown = 205, kFree = 254, kFull = 0;
  std::vector<uint8_t> cells(static_cast<size_t>(columns) * rows, kUnknown);

  // Rays along every row and column, at several heights. Whatever they meet is a wall there.
  const int floors = std::max(2, static_cast<int>(std::ceil((high - low) / 0.05)) + 1);
  const auto along = [&](const Vec3 &start, const Vec3 &way, double length) {
    rs_id inside = 0;
    for (double at = 0; at < length;) {
      rs_id what = 0;
      double hit = scene.Cast(start, way, at, length, &what);
      if (!(hit < length)) return;
      const double next = hit + std::max(1e-3, cell / 4);
      // A wall on the line between two cells is in the one behind it; where the ray comes out again, in the one before.
      if (what == inside) hit -= 1e-3, inside = 0;
      else inside = what;
      const int x = static_cast<int>(std::floor((start[0] + way[0] * (hit + 5e-4) - left) / cell)), y = static_cast<int>(std::floor((start[1] + way[1] * (hit + 5e-4) - bottom) / cell));
      if (x >= 0 && y >= 0 && x < columns && y < rows) cells[static_cast<size_t>(y) * columns + x] = kFull;
      at = next;
    }
  };
  for (int f = 0; f < floors; ++f) {
    const double z = low + (high - low) * f / (floors - 1);
    for (int y = 0; y < rows; ++y) along({left, bottom + (y + 0.5) * cell, z}, {1, 0, 0}, columns * cell), along({left + columns * cell, bottom + (y + 0.5) * cell, z}, {-1, 0, 0}, columns * cell);
    for (int x = 0; x < columns; ++x) along({left + (x + 0.5) * cell, bottom, z}, {0, 1, 0}, rows * cell), along({left + (x + 0.5) * cell, bottom + rows * cell, z}, {0, -1, 0}, rows * cell);
  }

  // Free is what a robot can get to; the inside of things stays unknown.
  int sx = static_cast<int>(std::floor((from.first - left) / cell)), sy = static_cast<int>(std::floor((from.second - bottom) / cell));
  if (sx < 0 || sy < 0 || sx >= columns || sy >= rows) throw std::runtime_error("map: from=" + std::to_string(from.first) + "," + std::to_string(from.second) + " lies outside of it");
  const auto index = [&](int x, int y) { return static_cast<size_t>(y) * columns + x; };
  if (cells[index(sx, sy)] == kFull) throw std::runtime_error("map: something stands at from=" + std::to_string(from.first) + "," + std::to_string(from.second) + "; name a free place where the robot begins");
  std::deque<std::pair<int, int>> next{{sx, sy}};
  cells[index(sx, sy)] = kFree;
  size_t free = 1;
  while (!next.empty()) {
    const auto [x, y] = next.front();
    next.pop_front();
    for (const auto &[dx, dy] : {std::pair{1, 0}, {-1, 0}, {0, 1}, {0, -1}}) {
      const int a = x + dx, b = y + dy;
      if (a < 0 || b < 0 || a >= columns || b >= rows || cells[index(a, b)] != kUnknown) continue;
      cells[index(a, b)] = kFree, ++free, next.emplace_back(a, b);
    }
  }
  size_t full = 0;
  for (const uint8_t c : cells) full += c == kFull;

  std::error_code error;
  if (!file.parent_path().empty()) std::filesystem::create_directories(file.parent_path(), error);
  {
    std::ofstream out(picture, std::ios::binary);
    out << "P5\n# robosim, " << cell << " m a cell\n" << columns << ' ' << rows << "\n255\n";
    for (int y = rows - 1; y >= 0; --y) out.write(reinterpret_cast<const char *>(&cells[index(0, y)]), columns);
    std::ofstream about(plan);
    about << "image: " << std::filesystem::path(picture).filename().string() << "\nmode: trinary\nresolution: " << cell << "\norigin: [" << left << ", " << bottom << ", 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
    if (!out.flush() || !about.flush()) throw std::runtime_error("map: cannot write " + plan);
  }
  std::ostringstream out;
  out << "to=" << Quoted(plan) << " cells=" << columns << 'x' << rows << " resolution=" << cell << " origin=" << left << ',' << bottom << " free=" << std::round(free * cell * cell * 100) / 100
      << " occupied=" << std::round(full * cell * cell * 100) / 100;
  return out.str();
}

}  // namespace robosim

#include "terrain.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <mutex>
#include <stdexcept>
#include <string>

#include <gz/common/StringUtils.hh>
#include <gz/common/Util.hh>
#include <gz/common/geospatial/Dem.hh>
#include <gz/common/geospatial/ImageHeightmap.hh>

#include "thread.hpp"

namespace robosim {

std::shared_ptr<const Heights> ReadHeights(const rs_visual &v) {
  static std::mutex mutex;
  static std::map<std::string, std::weak_ptr<const Heights>> cache;
  std::lock_guard lock(mutex);
  char shape[128];
  std::snprintf(shape, sizeof shape, "|%d|%g|%g|%g", v.sampling, v.size[0], v.size[1], v.size[2]);
  auto &known = cache[std::string(v.mesh) + shape];
  if (auto heights = known.lock()) return heights;

  const std::string file = v.mesh, lower = gz::common::lowercase(file);
  if (file.empty()) throw std::runtime_error("the heightmap image was not found");
  std::unique_ptr<gz::common::HeightmapData> data;
  if (gz::common::EndsWith(lower, ".png") || gz::common::EndsWith(lower, ".jpg") || gz::common::EndsWith(lower, ".jpeg")) {
    auto image = std::make_unique<gz::common::ImageHeightmap>();
    if (image->Load(file) < 0) throw std::runtime_error("cannot read heightmap " + file);
    data = std::move(image);
  } else {
    auto dem = std::make_unique<gz::common::Dem>();
    if (dem->Load(file) < 0) throw std::runtime_error("cannot read heightmap " + file);
    data = std::move(dem);
  }
  if (data->Width() < 3 || data->Width() != data->Height()) throw std::runtime_error("a heightmap must be square: " + file);
  // The arithmetic of gz-physics, so that wheels stand on what is drawn. It spreads
  // the points a little closer than the size asks for: size / points, not points - 1.
  const int sampling = std::max(v.sampling, 1);
  const unsigned points = data->Width() * sampling - sampling + 1;
  const double high = data->MaxElevation() - data->MinElevation();
  const gz::math::Vector3d size(v.size[0], v.size[1], v.size[2]);
  const gz::math::Vector3d scale(size.X() / points, size.Y() / points, high > 0 ? std::fabs(size.Z()) / high : 1);
  std::vector<float> rows;
  data->FillHeightMap(sampling, points, size, scale, false, rows);

  auto out = std::make_shared<Heights>();
  out->columns = out->rows = points;
  out->size[0] = scale.X() * (points - 1), out->size[1] = scale.Y() * (points - 1);
  out->values.resize(rows.size());
  for (unsigned y = 0; y < points; ++y)  // the first row of the image is the north
    std::copy_n(rows.begin() + size_t{points - 1 - y} * points, points, out->values.begin() + size_t{y} * points);
  const auto [lo, hi] = std::minmax_element(out->values.begin(), out->values.end());
  out->lowest = *lo, out->highest = *hi;
  constexpr uint32_t kBlock = Heights::kBlock;
  out->blocks = (out->columns - 1 + kBlock - 1) / kBlock;
  for (uint32_t j = 0; j * kBlock < out->rows - 1; ++j)
    for (uint32_t i = 0; i < out->blocks; ++i) {
      float top = -INFINITY;
      for (uint32_t y = j * kBlock; y <= std::min((j + 1) * kBlock, out->rows - 1); ++y)
        for (uint32_t x = i * kBlock; x <= std::min((i + 1) * kBlock, out->columns - 1); ++x) top = std::max(top, out->At(x, y));
      out->tops.push_back(top);
    }
  known = out;
  return out;
}

}  // namespace robosim

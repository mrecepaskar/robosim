#include "ground_kinds.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>

#include <gz/common/Image.hh>

namespace robosim {
namespace {
constexpr uint32_t kSteps = 24, kRows = 8;  // half months, and rows of numbers for each; see scripts/assets/fields.py

bool Begins(const std::string &s, const char *with) { return !s.rfind(with, 0); }

// The four bytes of each pixel, or nothing.
std::vector<uint8_t> Bytes(const std::string &file, uint32_t &width, uint32_t &height) {
  const gz::common::Image image(file);
  if (!image.Valid() || image.PixelFormat() != gz::common::Image::RGBA_INT8) return {};
  width = image.Width(), height = image.Height();
  const auto data = image.Data();
  const size_t pitch = data.size() / std::max(1u, height);
  if (pitch < size_t{4} * width) return {};
  std::vector<uint8_t> out;
  out.reserve(size_t{4} * width * height);
  for (uint32_t y = 0; y < height; ++y) out.insert(out.end(), data.begin() + y * pitch, data.begin() + y * pitch + 4 * size_t{width});
  return out;
}
}  // namespace

GroundKind KindOfSurface(const std::string &name) {
  static const struct { const char *begins; GroundKind kind; } known[] = {
      {"snow", kSnow}, {"ice", kSnow},
      {"asphalt", kRoad}, {"track", kRoad}, {"yard", kRoad},
      {"sandstone", kRock}, {"sand", kSand},
      {"gravel", kStones}, {"scree", kStones}, {"stone_plates", kStones}, {"river_stones", kStones}, {"ground_rock", kStones}, {"wash", kStones},
      {"rock_", kRock}, {"limestone", kRock}, {"lava", kRock}, {"tuff", kRock},
      {"soil_", kSoil}, {"salt_", kSoil}, {"clay_", kSoil}, {"mud", kSoil}, {"dirt", kSoil}, {"forest_soil", kSoil}, {"playa", kSoil},
      {"pasture", kGrass}, {"meadow", kGrass}, {"fallow", kGrass}, {"weeds", kGrass}, {"steppe", kGrass}, {"grass", kGrass}, {"reeds", kGrass}, {"turf_", kGrass}, {"moss", kGrass},
      {"cereal_", kCrops}, {"wheat_", kCrops}, {"barley_", kCrops}, {"stubble", kCrops}, {"straw", kCrops}, {"maize", kCrops}, {"sunflower", kCrops}, {"canola", kCrops}, {"beet", kCrops},
      {"potato", kCrops}, {"cotton", kCrops}, {"pulses", kCrops}, {"alfalfa", kCrops}, {"lavender", kCrops}, {"vineyard", kCrops}};
  for (const auto &k : known)
    if (Begins(name, k.begins)) return k.kind;
  return kUnknownGround;
}

GroundMapOf::GroundMapOf(const GroundLook &look) : west_(look.field_place[0]), north_(look.field_place[1]), size_(look.field_place[2]) {
  if (look.fields.empty() || size_ <= 0) return;
  const auto folder = std::filesystem::path(look.fields).parent_path();
  std::vector<GroundKind> layers;
  std::ifstream names(folder / "pictures.txt");
  for (std::string line; std::getline(names, line);)
    if (!line.empty()) layers.push_back(KindOfSurface(std::filesystem::path(line).filename().string()));
  uint32_t rows = 0;
  const auto numbers = Bytes(folder / "data.png", kinds_, rows);
  const auto places = Bytes(look.fields, width_, height_);
  if (numbers.empty() || places.empty() || rows < kRows * kSteps) return;
  kind_.assign(size_t{kSteps} * kinds_, kUnknownGround);
  for (uint32_t step = 0; step < kSteps; ++step)
    for (uint32_t i = 1; i < kinds_; ++i)
      if (const uint8_t layer = numbers[4 * (size_t{kRows * step + 2} * kinds_ + i)]; layer < layers.size()) kind_[size_t{step} * kinds_ + i] = layers[layer];
  // The number is in red and, from 256 on, in what the cover lacks.
  field_.resize(size_t{width_} * height_);
  for (size_t i = 0; i < field_.size(); ++i) field_[i] = static_cast<uint16_t>(places[4 * i] + 256 * ((255 - places[4 * i + 3]) & 3));
}

GroundKind GroundMapOf::At(double x, double y, double season, double steep) const {
  if (field_.empty()) return kUnknownGround;
  const double u = (x - west_) / size_ * width_, v = (north_ - y) / size_ * height_;
  if (u < 0 || v < 0 || u >= width_ || v >= height_) return kUnknownGround;
  const uint32_t field = field_[size_t{static_cast<uint32_t>(v)} * width_ + static_cast<uint32_t>(u)];
  if (!field || field >= kinds_) return steep > 0.9 ? kRock : kUnknownGround;
  const int step = std::clamp(static_cast<int>(std::floor((season - 1) * 2)), 0, static_cast<int>(kSteps) - 1);
  return static_cast<GroundKind>(kind_[size_t(step) * kinds_ + field]);
}

}  // namespace robosim

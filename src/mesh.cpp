#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <gz/common/Material.hh>
#include <gz/common/Mesh.hh>
#include <gz/common/MeshManager.hh>
#include <gz/common/Pbr.hh>
#include <gz/common/SubMesh.hh>

#include "actors.hpp"
#include "mesh.hpp"
#include "robosim/core.h"
#include "thread.hpp"

std::mutex &robosim::MeshMutex() {
  static std::mutex mutex;
  return mutex;
}

namespace {

struct Part {
  std::vector<float> positions, normals, uvs;
  std::vector<uint32_t> indices;
};

// rs_mesh is the first member, so the public pointer is also the owner's.
struct OwnedMesh {
  rs_mesh view{};
  std::vector<rs_submesh> submeshes;
  std::vector<Part> parts;
};

void SetMaterial(rs_submesh &out, const gz::common::Material *m) {
  const gz::math::Color c = m ? m->Diffuse() : gz::math::Color(0.7f, 0.7f, 0.7f, 1);
  out.diffuse[0] = c.R(), out.diffuse[1] = c.G(), out.diffuse[2] = c.B(), out.diffuse[3] = c.A();
  out.roughness = 0.5f;
  std::string texture = m ? m->TextureImage() : "";
  if (const auto *pbr = m ? m->PbrMaterial() : nullptr) {
    out.metallic = static_cast<float>(pbr->Metalness());
    out.roughness = static_cast<float>(pbr->Roughness());
    if (!pbr->AlbedoMap().empty()) texture = pbr->AlbedoMap();
  }
  std::snprintf(out.albedo_map, sizeof out.albedo_map, "%s", texture.c_str());
}

// `moved` has other places for its points and normals, or is null.
Part ReadPart(const gz::common::SubMesh &from, const gz::math::Vector3d &offset, const robosim::ActorPart *moved = nullptr) {
  Part p;
  const unsigned n = from.VertexCount();
  const bool has_uv = from.TexCoordCount() >= n;
  const bool has_normals = from.NormalCount() >= n;
  p.positions.reserve(n * 3);
  p.normals.assign(n * 3, 0.0f);
  for (unsigned i = 0; i < n; ++i) {
    const auto v = from.Vertex(i) + offset;
    for (int k = 0; k < 3; ++k) p.positions.push_back(static_cast<float>(v[k]));
    if (has_normals)
      for (int k = 0; k < 3; ++k) p.normals[i * 3 + k] = static_cast<float>(from.Normal(i)[k]);
    if (has_uv) {
      p.uvs.push_back(static_cast<float>(from.TexCoord(i).X()));
      p.uvs.push_back(static_cast<float>(from.TexCoord(i).Y()));
    }
  }
  if (moved) p.positions = moved->positions;
  if (moved && has_normals) p.normals = moved->normals;
  const unsigned count = from.IndexCount() / 3 * 3;
  p.indices.reserve(count);
  for (unsigned i = 0; i < count; ++i) {
    const int index = from.Index(i);
    if (index < 0 || static_cast<unsigned>(index) >= n)
      throw std::runtime_error("the mesh has an index out of range");
    p.indices.push_back(static_cast<uint32_t>(index));
  }
  if (!has_normals) {  // area-weighted average of the triangles around each vertex
    const auto at = [&](uint32_t i) {
      return gz::math::Vector3d(p.positions[i * 3], p.positions[i * 3 + 1], p.positions[i * 3 + 2]);
    };
    for (size_t t = 0; t < p.indices.size(); t += 3) {
      const uint32_t *i = &p.indices[t];
      const auto normal = (at(i[1]) - at(i[0])).Cross(at(i[2]) - at(i[0]));
      for (int c = 0; c < 3; ++c)
        for (int k = 0; k < 3; ++k) p.normals[i[c] * 3 + k] += static_cast<float>(normal[k]);
    }
  }
  for (unsigned i = 0; i < n; ++i) {
    float *v = &p.normals[i * 3];
    const float length = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (length > 0) v[0] /= length, v[1] /= length, v[2] /= length;
    else v[2] = 1;
  }
  return p;
}

OwnedMesh *Load(const std::string &file, const std::string &submesh, bool center) {
  std::lock_guard lock(robosim::MeshMutex());
  const auto actor = robosim::ReadActorMesh(file);
  auto *manager = gz::common::MeshManager::Instance();
  const gz::common::Mesh *mesh = manager->Load(actor ? actor->file : file);
  if (!mesh) throw std::runtime_error("cannot read mesh: " + file);

  auto owned = std::make_unique<OwnedMesh>();
  for (unsigned i = 0; i < mesh->SubMeshCount(); ++i) {
    const auto from = mesh->SubMeshByIndex(i).lock();
    if (!from || (!submesh.empty() && from->Name() != submesh)) continue;
    if (from->SubMeshPrimitiveType() != gz::common::SubMesh::TRIANGLES) continue;
    const bool move = center && !submesh.empty();
    Part part = ReadPart(*from, move ? (from->Min() + from->Max()) * -0.5 : gz::math::Vector3d::Zero, actor ? &actor->parts[i] : nullptr);
    if (part.indices.empty()) continue;
    rs_submesh out{};
    std::snprintf(out.name, sizeof out.name, "%s", from->Name().c_str());
    const auto material = from->GetMaterialIndex();
    SetMaterial(out, material ? mesh->MaterialByIndex(*material).get() : nullptr);
    owned->submeshes.push_back(out);
    owned->parts.push_back(std::move(part));
  }
  if (owned->parts.empty())
    throw std::runtime_error("no triangles in " + file + (submesh.empty() ? "" : ", submesh " + submesh));

  for (size_t i = 0; i < owned->parts.size(); ++i) {
    const Part &p = owned->parts[i];
    rs_submesh &out = owned->submeshes[i];
    out.vertex_count = p.positions.size() / 3;
    out.index_count = p.indices.size();
    out.positions = p.positions.data();
    out.normals = p.normals.data();
    out.uvs = p.uvs.empty() ? nullptr : p.uvs.data();
    out.indices = p.indices.data();
  }
  owned->view = {owned->submeshes.size(), owned->submeshes.data()};
  return owned.release();
}

}  // namespace

extern "C" {

const rs_mesh *rs_mesh_load(const char *file, const char *submesh, int center, char *err,
                            size_t err_size) {
  robosim::PrepareThread();
  try {
    if (!file || !*file) throw std::runtime_error("file is required");
    return &Load(file, submesh ? submesh : "", center != 0)->view;
  } catch (const std::exception &e) {
    if (err && err_size) std::snprintf(err, err_size, "%s", e.what());
  } catch (...) {
    if (err && err_size) std::snprintf(err, err_size, "unknown error");
  }
  return nullptr;
}

size_t rs_mesh_instances(const char *file, rs_instance *out, size_t capacity) {
  robosim::PrepareThread();
  size_t count = 0;
  try {
    if (!file || !*file) return 0;
    std::ifstream in(std::string(file) + ".instances");
    std::string line;
    while (std::getline(in, line)) {
      std::istringstream words(line);
      rs_instance i{};
      if (!(words >> i.x >> i.y >> i.z >> i.yaw >> i.scale)) continue;
      if (!(words >> i.color[0] >> i.color[1] >> i.color[2])) i.color[0] = i.color[1] = i.color[2] = 1;
      if (out && count < capacity) out[count] = i;
      ++count;
    }
  } catch (...) {
  }
  return count;
}

size_t rs_mesh_levels(const char *file, rs_mesh_level *out, size_t capacity) {
  robosim::PrepareThread();
  size_t count = 0;
  try {
    if (!file || !*file) return 0;
    const std::string whole = file, folder = whole.substr(0, whole.find_last_of('/') + 1);
    std::ifstream in(whole + ".levels");
    double distance;
    std::string name;
    while (in >> distance >> name) {
      if (out && count < capacity) {
        out[count].distance = distance;
        std::snprintf(out[count].mesh, sizeof out[count].mesh, "%s", name == "-" ? "" : (folder + name).c_str());
      }
      ++count;
    }
  } catch (...) {
  }
  return count;
}

int rs_mesh_glow(const char *file, rs_glow *out) {
  robosim::PrepareThread();
  try {
    if (!file || !*file || !out) return 0;
    std::ifstream in(std::string(file) + ".glow");
    rs_glow g{};
    if (!(in >> g.color[0] >> g.color[1] >> g.color[2] >> g.luminance >> g.share)) return 0;
    rs_glow with = g;
    if (in >> with.candela >> with.range >> with.at[0] >> with.at[1] >> with.at[2]) g = with;
    *out = g;
    return 1;
  } catch (...) {
  }
  return 0;
}

rs_finish rs_mesh_finish(const char *file, float *hidden) {
  robosim::PrepareThread();
  try {
    if (!file || !*file) return RS_FINISH_PLAIN;
    std::ifstream in(std::string(file) + ".finish");
    std::string kind;
    if (!(in >> kind)) return RS_FINISH_PLAIN;
    if (kind == "paint") return RS_FINISH_PAINT;
    if (kind == "water") return RS_FINISH_WATER;
    if (kind != "glass") return RS_FINISH_PLAIN;
    float share = 0.3f;
    if (!(in >> share) || !(share >= 0 && share <= 1)) share = 0.3f;
    if (hidden) *hidden = share;
    return RS_FINISH_GLASS;
  } catch (...) {
  }
  return RS_FINISH_PLAIN;
}

int rs_mesh_water(const char *file, rs_water *out) {
  robosim::PrepareThread();
  try {
    if (!file || !*file || !out) return 0;
    std::ifstream in(std::string(file) + ".finish");
    std::string word;
    if (!(in >> word) || word != "water") return 0;
    rs_water w{8, 300000, {0, 60, 0}, 0, 0};
    const auto number = [&](float &to, float low, float high) {
      float v;
      if (!(in >> v) || !std::isfinite(v)) throw std::runtime_error("a number is missing");
      to = std::clamp(v, low, high);
    };
    while (in >> word) {
      if (word == "clear") number(w.clear, 0.05f, 60);
      else if (word == "fetch") number(w.fetch, 1, 1e6f);
      else if (word == "swell") number(w.swell[0], 0, 12), number(w.swell[1], 5, 400), number(w.swell[2], -360, 360);
      else if (word == "mesh") number(w.step, 0, 100), number(w.reach, 0, 1e5f);
      else throw std::runtime_error("unknown word");
    }
    *out = w;
    return 1;
  } catch (...) {
  }
  return 0;
}

int rs_image_season(const char *file, rs_season *out) {
  robosim::PrepareThread();
  try {
    if (!file || !*file || !out) return 0;
    const std::string whole = file, folder = whole.substr(0, whole.find_last_of('/') + 1);
    std::ifstream in(whole + ".season");
    if (!in) return 0;
    rs_season s{};
    std::string line, key, name;
    while (std::getline(in, line)) {
      std::istringstream words(line);
      if (!(words >> key)) continue;
      const auto numbers = [&](auto *to, int many) {
        for (int i = 0; i < many; ++i)
          if (double v; words >> v && std::isfinite(v)) to[i] = v;
      };
      const auto path = [&](char (&to)[1024]) {
        if (words >> name) std::snprintf(to, sizeof to, "%s", (folder + name).c_str());
      };
      if (key == "picture") path(s.picture);
      else if (key == "bloom") path(s.bloom), numbers(s.flower, 2);
      else if (key == "out") numbers(s.out, 2);
      else if (key == "turn") numbers(s.turn, 2);
      else if (key == "fall") numbers(s.fall, 2);
      else if (key == "late") numbers(&s.late, 1);
      else if (key == "twig") numbers(s.twig, 3);
      else if (key == "autumn") numbers(&s.autumn[0][0], 9);
    }
    if (!*s.picture) return 0;
    *out = s;
    return 1;
  } catch (...) {
  }
  return 0;
}

void rs_mesh_free(const rs_mesh *mesh) {
  delete reinterpret_cast<const OwnedMesh *>(mesh);
}
}

#include "actors.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <mutex>
#include <stdexcept>

#include <gz/common/KeyFrame.hh>
#include <gz/common/Mesh.hh>
#include <gz/common/MeshManager.hh>
#include <gz/common/NodeAnimation.hh>
#include <gz/common/Skeleton.hh>
#include <gz/common/SkeletonAnimation.hh>
#include <gz/common/SkeletonNode.hh>
#include <gz/common/SubMesh.hh>

#include "mesh.hpp"

namespace robosim {

using gz::common::Skeleton;
using gz::math::Matrix4d;
using gz::math::Pose3d;
using gz::math::Vector3d;
using Clock = std::chrono::steady_clock;

namespace {
constexpr double kRate = 30;       // frames a second
constexpr double kMostFrames = 600;  // of one animation; longer ones get fewer a second

Clock::time_point At(double seconds) { return Clock::time_point(std::chrono::milliseconds(static_cast<int64_t>(seconds * 1000))); }
double Seconds(Clock::duration d) { return std::chrono::duration<double>(d).count(); }

struct Clip {
  std::string name;
  unsigned index = 0;    // in the skeleton
  double length = 0;     // seconds
  uint32_t first = 0, count = 1;  // frames
  std::vector<std::pair<double, double>> along;  // time and x of the root, where the steps follow the path

  uint32_t Frame(double seconds) const {
    if (length <= 0) return first;
    const auto k = static_cast<int64_t>(std::floor(seconds / length * count + 0.5));
    return first + static_cast<uint32_t>(((k % count) + count) % count);
  }
};
}  // namespace

struct Look {
  std::string file;
  uint32_t number = 0, frames = 0;
  const gz::common::Mesh *mesh = nullptr;
  gz::common::SkeletonPtr skeleton;
  std::vector<Clip> clips;  // the skin's own animation first, then those of the description

  const Clip *Find(const std::string &name) const {
    for (size_t i = clips.size(); i-- > 0;)
      if (clips[i].name == name) return &clips[i];
    return nullptr;
  }

  // The frame at which the feet have gone `distance`, as gz-sim computes it.
  uint32_t FrameAlong(const Clip &clip, double distance) const {
    const double last = clip.along.back().second;
    double x = std::max(distance, clip.along.front().second);
    if (x > last) x = std::fmod(x, last);
    size_t i = 1;
    while (i + 1 < clip.along.size() && clip.along[i].second < x) ++i;
    const auto &[t0, x0] = clip.along[i - 1];
    const auto &[t1, x1] = clip.along[i];
    return clip.Frame(x1 > x0 ? t0 + (t1 - t0) * std::clamp((x - x0) / (x1 - x0), 0.0, 1.0) : t0);
  }
};

namespace {

std::vector<std::shared_ptr<const Look>> &Looks() {
  static std::vector<std::shared_ptr<const Look>> all;
  return all;
}

// With the mesh manager locked.
std::shared_ptr<const Look> MakeLook(const std::string &skin, const std::vector<std::pair<const sdf::Animation *, std::string>> &animations) {
  std::string key = skin;
  for (const auto &[a, file] : animations) key += '|' + a->Name() + '|' + file + '|' + std::to_string(a->Scale()) + '|' + std::to_string(a->InterpolateX());
  static std::map<std::string, std::shared_ptr<const Look>> known;
  auto &entry = known[key];
  if (entry) return entry;

  auto *manager = gz::common::MeshManager::Instance();
  auto look = std::make_shared<Look>();
  look->file = skin;
  look->mesh = manager->Load(skin);
  if (!look->mesh) throw std::runtime_error("cannot read the skin " + skin);
  look->skeleton = look->mesh->MeshSkeleton();
  if (look->skeleton) {
    Skeleton &bones = *look->skeleton;
    const std::string root = bones.RootNode()->Name();
    const auto add = [&](const std::string &name, unsigned index, double scale, bool interpolate) {
      const auto *animation = bones.Animation(index);
      Clip c;
      c.name = name, c.index = index, c.length = animation->Length() * scale;
      c.count = static_cast<uint32_t>(std::clamp(std::round(c.length * kRate), 1.0, kMostFrames));
      c.first = look->frames;
      look->frames += c.count;
      if (const auto *path = interpolate ? animation->NodeAnimationByName(root) : nullptr; path && path->FrameCount() > 1) {
        for (unsigned k = 0; k < path->FrameCount(); ++k) {
          const auto [time, place] = path->KeyFrame(k);
          c.along.emplace_back(time * scale, place.Translation().X());
        }
        if (c.along.back().second - c.along.front().second < 1e-3 || c.along.back().second <= 0) c.along.clear();
      }
      look->clips.push_back(std::move(c));
    };
    if (bones.AnimationCount() > 0) add(skin, 0, 1, false);
    for (const auto &[a, file] : animations) {
      std::string end = file.substr(file.rfind('.') + 1);
      std::transform(end.begin(), end.end(), end.begin(), ::tolower);
      if (end == "bvh") {
        if (!bones.AddBvhAnimation(file, a->Scale())) throw std::runtime_error("cannot read the animation " + file);
        add(a->Name(), bones.AnimationCount() - 1, 1, a->InterpolateX());
        continue;
      }
      const auto *from = manager->Load(file);
      const auto source = from ? from->MeshSkeleton() : nullptr;
      if (!source || !source->AnimationCount()) throw std::runtime_error("no animation in " + file);
      // Under a name of its own: loaders call the first one of every file the same.
      auto *copy = new gz::common::SkeletonAnimation(a->Name() + '@' + file);
      for (unsigned i = 0; i < bones.NodeCount(); ++i) {
        const std::string node = bones.NodeByHandle(i)->Name();
        const auto *track = source->Animation(0)->NodeAnimationByName(node);
        for (unsigned k = 0; track && k < track->FrameCount(); ++k) {
          const auto [time, place] = track->KeyFrame(k);
          copy->AddKeyFrame(node, time, place);
        }
      }
      bones.AddAnimation(copy);
      add(a->Name(), bones.AnimationCount() - 1, 1, a->InterpolateX());
    }
  }
  look->frames = std::max(look->frames, 1u);
  look->number = static_cast<uint32_t>(Looks().size());
  Looks().push_back(look);
  return entry = look;
}

}  // namespace

ActorMotion::ActorMotion(const sdf::Actor &actor, const std::function<std::string(const std::string &, const std::string &)> &find) {
  const std::string skin = actor.SkinFilename();
  if (!skin.empty() && skin != "__default__") {
    const std::string file = find(skin, actor.FilePath());
    if (file.empty()) throw std::runtime_error("cannot find the skin " + skin);
    std::vector<std::pair<const sdf::Animation *, std::string>> animations;
    for (uint64_t i = 0; i < actor.AnimationCount(); ++i) {
      const auto *a = actor.AnimationByIndex(i);
      animations.emplace_back(a, find(a->Filename(), a->FilePath()));
    }
    std::lock_guard lock(MeshMutex());
    look_ = MakeLook(file, animations);
    scale_ = actor.SkinScale();
  }
  start_ = actor.ScriptDelayStart();
  loop_ = actor.ScriptLoop();
  double time = 0;
  for (uint64_t i = 0; i < actor.TrajectoryCount(); ++i) {
    const auto *t = actor.TrajectoryByIndex(i);
    if (!t || !t->WaypointCount()) continue;
    gz::common::TrajectoryInfo path;
    path.SetId(static_cast<unsigned>(t->Id()));
    const Clip *clip = look_ ? look_->Find(t->Type()) : nullptr;
    if (!clip && look_ && !look_->clips.empty()) clip = &look_->clips.front();
    path.SetAnimIndex(clip ? static_cast<unsigned>(clip - look_->clips.data()) : 0);
    std::map<Clock::time_point, Pose3d> points;
    for (uint64_t j = 0; j < t->WaypointCount(); ++j) points[robosim::At(t->WaypointByIndex(j)->Time())] = t->WaypointByIndex(j)->Pose();
    path.SetWaypoints(points, t->Tension());
    const double duration = Seconds(path.Duration());
    path.SetStartTime(robosim::At(time));
    path.SetEndTime(robosim::At(time + duration));
    time += duration;
    paths_.push_back(path);
  }
  follows_ = !paths_.empty();
  length_ = follows_ ? time : look_ && !look_->clips.empty() ? look_->clips.front().length : 0;
}

ActorMotion::State ActorMotion::At(double seconds) const {
  State out;
  double t = std::max(0.0, seconds - start_);
  if (length_ <= 0) t = 0;
  else if (t > length_) t = loop_ ? std::fmod(t, length_) : length_;
  if (!follows_) {
    if (look_ && !look_->clips.empty()) out.frame = look_->clips.front().Frame(loop_ ? t : std::min(t, length_ * (1 - 1.0 / look_->clips.front().count)));
    return out;
  }
  const gz::common::TrajectoryInfo *path = &paths_.back();
  for (const auto &p : paths_)
    if (t <= Seconds(p.EndTime().time_since_epoch())) {
      path = &p;
      break;
    }
  t = std::clamp(t - Seconds(path->StartTime().time_since_epoch()), 0.0, Seconds(path->Duration()));
  gz::common::PoseKeyFrame key(0);
  path->Waypoints()->Time(t);
  path->Waypoints()->InterpolatedKeyFrame(key);
  out.pose = Pose3d(key.Translation(), key.Rotation());
  if (look_ && !look_->clips.empty()) {
    const Clip &clip = look_->clips[path->AnimIndex()];
    const double distance = path->DistanceSoFar(std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(t)));
    out.frame = !clip.along.empty() && distance > 1e-6 ? look_->FrameAlong(clip, distance) : clip.Frame(t);
  }
  return out;
}

std::optional<uint32_t> ActorMotion::FrameOf(const std::string &animation, double seconds) const {
  const Clip *clip = look_ ? look_->Find(animation) : nullptr;
  return clip ? std::optional(clip->Frame(seconds)) : std::nullopt;
}

std::string ActorMotion::Mesh() const {
  // Without a path the animation itself moves the body.
  return look_ ? (follows_ ? "actor:" : "actor-free:") + std::to_string(look_->number) : "";
}

uint32_t ActorMotion::Frames() const { return look_ ? look_->frames : 0; }

std::optional<ActorMesh> ReadActorMesh(const std::string &name) {
  unsigned number = 0, frame = 0;
  const bool free = name.rfind("actor-free:", 0) == 0;
  if (!free && name.rfind("actor:", 0) != 0) return std::nullopt;
  if (std::sscanf(name.c_str() + name.find(':'), ":%u:%u", &number, &frame) < 1 || number >= Looks().size()) throw std::runtime_error("no such actor: " + name);
  const Look &look = *Looks()[number];
  if (frame >= look.frames) throw std::runtime_error("no such frame: " + name);

  // Where the skin's points go with each bone: from the pose it was drawn in to the one of now.
  std::vector<Matrix4d> moves;
  if (look.skeleton && !look.clips.empty()) {
    Skeleton &bones = *look.skeleton;
    const Clip *clip = &look.clips.front();
    for (const Clip &c : look.clips)
      if (frame >= c.first) clip = &c;
    const auto *animation = bones.Animation(clip->index);
    const double time = animation->Length() * (frame - clip->first) / clip->count;
    std::map<std::string, Matrix4d> now;
    for (const auto &[node, place] : animation->PoseAt(time, true))
      now[bones.NodeNameAnimToSkin(clip->index, node)] = bones.AlignTranslation(clip->index, node) * place * bones.AlignRotation(clip->index, node);
    if (const auto root = now.find(bones.RootNode()->Name()); root != now.end() && !free) root->second.SetTranslation(Vector3d::Zero);
    moves.resize(bones.NodeCount(), Matrix4d::Identity);
    std::map<const gz::common::SkeletonNode *, std::pair<Matrix4d, Matrix4d>> done;  // drawn, now
    const std::function<const std::pair<Matrix4d, Matrix4d> &(const gz::common::SkeletonNode *)> place =
        [&](const gz::common::SkeletonNode *node) -> const std::pair<Matrix4d, Matrix4d> & {
      if (const auto known = done.find(node); known != done.end()) return known->second;
      auto drawn = node->Transform();
      const auto moved = now.find(node->Name());
      auto here = moved != now.end() ? moved->second : drawn;
      if (node->Parent()) {
        const auto parent = place(node->Parent());
        drawn = parent.first * drawn, here = parent.second * here;
      }
      return done[node] = {drawn, here};
    };
    for (unsigned i = 0; i < bones.NodeCount(); ++i) {
      const auto &[drawn, here] = place(bones.NodeByHandle(i));
      moves[i] = here * drawn.Inverse();
    }
  }

  ActorMesh out;
  out.file = look.file;
  for (unsigned s = 0; s < look.mesh->SubMeshCount(); ++s) {
    const auto from = look.mesh->SubMeshByIndex(s).lock();
    ActorPart part;
    const unsigned n = from ? from->VertexCount() : 0;
    std::vector<Vector3d> points(n), normals(n);
    std::vector<double> weights(n, 0);
    const bool has_normals = n && from->NormalCount() >= n;
    const auto turn = [](const Matrix4d &m, const Vector3d &v) {
      return Vector3d(m(0, 0) * v.X() + m(0, 1) * v.Y() + m(0, 2) * v.Z(), m(1, 0) * v.X() + m(1, 1) * v.Y() + m(1, 2) * v.Z(),
                      m(2, 0) * v.X() + m(2, 1) * v.Y() + m(2, 2) * v.Z());
    };
    for (unsigned k = 0; from && k < from->NodeAssignmentsCount(); ++k) {
      const auto a = from->NodeAssignmentByIndex(k);
      if (a.vertexIndex >= n || a.nodeIndex >= moves.size()) continue;
      const Matrix4d &m = moves[a.nodeIndex];
      points[a.vertexIndex] += (m * from->Vertex(a.vertexIndex)) * a.weight;
      if (has_normals) normals[a.vertexIndex] += turn(m, from->Normal(a.vertexIndex)) * a.weight;
      weights[a.vertexIndex] += a.weight;
    }
    for (unsigned i = 0; i < n; ++i) {
      if (weights[i] > 1e-6) points[i] /= weights[i];
      else points[i] = from->Vertex(i), normals[i] = has_normals ? from->Normal(i) : Vector3d::Zero;
      for (int k = 0; k < 3; ++k) part.positions.push_back(static_cast<float>(points[i][k]));
      if (has_normals)
        for (int k = 0; k < 3; ++k) part.normals.push_back(static_cast<float>(normals[i][k]));
    }
    out.parts.push_back(std::move(part));
  }
  return out;
}

}  // namespace robosim

// What the pictures show: the physics goes in steps, a picture is of any moment. Showing the last step makes what moves
// jump, because now four and now five steps fall between two pictures. So the last steps are kept, the poses of a moment
// are found between two of them, and a clock for a window tells which moment comes next.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <vector>

#include "backend.hpp"

namespace robosim {

inline rs_pose Between(const rs_pose &a, const rs_pose &b, double part) {
  rs_pose out;
  double far = 0, same = 0;
  for (int i = 0; i < 3; ++i) far += (b.p[i] - a.p[i]) * (b.p[i] - a.p[i]);
  if (far > 4) return part < 1 ? a : b;  // what was put somewhere else did not fly there
  for (int i = 0; i < 3; ++i) out.p[i] = a.p[i] + (b.p[i] - a.p[i]) * part;
  for (int i = 0; i < 4; ++i) same += a.q[i] * b.q[i];
  const double sign = same < 0 ? -1 : 1, angle = std::acos(std::min(std::abs(same), 1.0)), sine = std::sin(angle);
  const double wa = sine > 1e-6 ? std::sin((1 - part) * angle) / sine : 1 - part, wb = sine > 1e-6 ? std::sin(part * angle) / sine : part;
  double size = 0;
  for (int i = 0; i < 4; ++i) out.q[i] = wa * a.q[i] + sign * wb * b.q[i], size += out.q[i] * out.q[i];
  for (double &q : out.q) q /= std::sqrt(size);
  return out;
}

// The last steps. Any thread.
class Steps {
 public:
  void Add(std::shared_ptr<const Snapshot> now) {
    std::lock_guard lock(mutex_);
    if (!kept_.empty() && now->sim_time_ns < kept_.back()->sim_time_ns) kept_.clear();  // the world began again
    if (!kept_.empty() && now->sim_time_ns == kept_.back()->sim_time_ns) kept_.back() = std::move(now);
    else kept_.push_back(std::move(now));
    if (kept_.size() > 128) kept_.pop_front();
  }

  // The world at that moment: things and settings as they are in `latest`, the poses between the two steps around it.
  // The nearest moment that is known when it is none of those kept; sim_time_ns tells.
  std::shared_ptr<const Snapshot> At(int64_t time, const std::shared_ptr<const Snapshot> &latest) const {
    if (time >= latest->sim_time_ns) return latest;
    std::shared_ptr<const Snapshot> a, b;
    {
      std::lock_guard lock(mutex_);
      const auto after = std::upper_bound(kept_.begin(), kept_.end(), time, [](int64_t t, const auto &s) { return t < s->sim_time_ns; });
      if (after == kept_.end()) return latest;
      b = *after, a = after == kept_.begin() ? b : *(after - 1);
    }
    time = std::max(time, a->sim_time_ns);
    const double part = b->sim_time_ns > a->sim_time_ns ? static_cast<double>(time - a->sim_time_ns) / static_cast<double>(b->sim_time_ns - a->sim_time_ns) : 0;
    auto out = std::make_shared<Snapshot>(*latest);
    out->sim_time_ns = time;
    for (size_t i = 0; i < out->poses.size(); ++i) {
      auto &pose = out->poses[i];
      const auto *from = Find(a->poses, pose.id, i), *to = Find(b->poses, pose.id, i);
      if (from && to) pose.pose = Between(from->pose, to->pose, part), pose.frame = part < 1 ? from->frame : to->frame;
      else if (to) pose = *to;
    }
    return out;
  }

 private:
  // Nearly always at the same place in the list.
  static const rs_entity_pose *Find(const std::vector<rs_entity_pose> &in, rs_id id, size_t guess) {
    if (guess < in.size() && in[guess].id == id) return &in[guess];
    for (const auto &p : in)
      if (p.id == id) return &p;
    return nullptr;
  }

  mutable std::mutex mutex_;
  std::deque<std::shared_ptr<const Snapshot>> kept_;
};

// The clock of a window that shows a running world. It goes as evenly as the pictures come, a little behind the physics,
// so that the step after the moment shown is there already. One thread.
class WindowClock {
 public:
  // `passed`: seconds since the last picture; `latest`: time of the last step; `step`: its length. Gives the next moment.
  int64_t Next(double passed, int64_t latest, int64_t step) {
    const double now = latest * 1e-9;
    passed = std::clamp(passed, 0.0, 1.0);
    wall_ += passed;
    if (now < latest_ || shown_ < 0) Start(now);
    if (now > latest_) moved_ = wall_;
    latest_ = now;
    seen_.push_back({wall_, now});
    while (seen_.size() > 2 && wall_ - seen_[1].wall > 1) seen_.pop_front();
    // Within a frame or two the world stands: a pause. Then its last step is what there is to see.
    if (wall_ - moved_ > 0.1) return shown_ = now, Start(now), latest;
    const double span = wall_ - seen_.front().wall, rate = span > 0 ? (now - seen_.front().sim) / span : 0;
    // How long a picture takes is measured with noise that the screen does not have.
    frame_ = frame_ <= 0 || passed > 2 * frame_ || passed < frame_ / 2 ? passed : frame_ + (passed - frame_) * 0.05;
    const double wanted = now - 1.5e-9 * static_cast<double>(step) - 0.005 * rate;
    double next = shown_ + frame_ * rate;
    if (std::abs(wanted - next) > std::max(0.1 * rate, 1e-8 * static_cast<double>(step))) next = wanted;  // it hung
    else next += (wanted - next) * (1 - std::exp(-2 * passed));
    shown_ = std::clamp(next, shown_, now);
    return shown_ >= now ? latest : std::llround(shown_ * 1e9);
  }

 private:
  struct Seen { double wall, sim; };
  void Start(double now) { shown_ = now, moved_ = wall_, frame_ = 0, seen_.clear(); }
  double wall_ = 0, moved_ = 0, latest_ = 0, shown_ = -1, frame_ = 0;
  std::deque<Seen> seen_;
};

}  // namespace robosim

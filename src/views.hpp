#pragma once

#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include "robosim/core.h"

namespace robosim {

std::vector<rs_topic> Topics();

/// Listens to one topic. The messages arrive and are converted on a thread of gz-transport.
class View {
 public:
  /// `clock`: the simulation time in nanoseconds, for messages that bring none.
  View(const std::string &topic, std::shared_ptr<const std::atomic<int64_t>> clock);
  ~View();
  const rs_view_data &Read();
  void Keep(const std::string &number, bool keep);
  size_t Samples(const std::string &number, rs_sample *out, size_t capacity) const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace robosim

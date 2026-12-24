#pragma once

#include <memory>
#include <string>
#include <vector>

#include "robosim/core.h"

namespace robosim {

std::vector<rs_topic> Topics();

/// Listens to one topic. The messages arrive and are converted on a thread of gz-transport.
class View {
 public:
  explicit View(const std::string &topic);
  ~View();
  const rs_view_data &Read();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace robosim

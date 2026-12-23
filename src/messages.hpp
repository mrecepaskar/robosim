// Small helpers shared by everything that publishes messages.
#pragma once

#include <cstdint>
#include <string>

#include <gz/msgs/header.pb.h>
#include <sdf/Element.hh>
#include <sdf/Sensor.hh>

namespace robosim {

inline void SetTime(gz::msgs::Header *header, int64_t ns) {
  header->mutable_stamp()->set_sec(ns / 1'000'000'000);
  header->mutable_stamp()->set_nsec(static_cast<int32_t>(ns % 1'000'000'000));
}

inline void SetField(gz::msgs::Header *header, const char *key, const std::string &value) {
  auto *data = header->add_data();
  data->set_key(key);
  data->add_value(value);
}

// gz_frame_id when the SDF gives one, as gz-sim does; otherwise the name in our tree.
inline std::string SensorFrame(const sdf::Sensor &sensor, const std::string &tf_name) {
  const auto element = sensor.Element();
  std::string frame;
  if (element && element->HasElement("gz_frame_id")) frame = element->Get<std::string>("gz_frame_id");
  return frame.empty() ? tf_name : frame;
}

}  // namespace robosim

// Messages that a person or a program puts together as text and sends on any topic of Gazebo.
#pragma once

#include <map>
#include <mutex>
#include <string>

#include <gz/transport/Node.hh>

namespace robosim {

class Talk {
 public:
  // "topic=/x type=gz.msgs.Twist message="linear {x: 1}"" sends it, "type=gz.msgs.Twist" answers with an empty message
  // of that kind, nothing with the names of all kinds. Throws std::runtime_error with a message meant for the user.
  std::string Tell(const std::string &words);

 private:
  std::mutex mutex_;
  gz::transport::Node node_;
  std::map<std::string, gz::transport::Node::Publisher> publishers_;
};

}  // namespace robosim

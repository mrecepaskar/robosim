#include "talk.hpp"

#include <algorithm>
#include <chrono>
#include <thread>
#include <vector>

#include <google/protobuf/descriptor.h>
#include <google/protobuf/io/tokenizer.h>
#include <google/protobuf/text_format.h>
#include <gz/msgs/Factory.hh>
#include <gz/transport/TopicUtils.hh>

#include "words.hpp"

namespace robosim {
namespace {
using google::protobuf::Descriptor;
using google::protobuf::FieldDescriptor;

// All that can be filled in, as text: "linear { x: 0 y: 0 z: 0 }". Lists get one entry; the header is left out.
std::string Blank(const Descriptor &kind, int depth) {
  std::string out;
  for (int i = 0; i < kind.field_count(); ++i) {
    const FieldDescriptor &f = *kind.field(i);
    if (f.name() == "header" || out.size() > 1500) continue;
    std::string value;
    switch (f.cpp_type()) {
      case FieldDescriptor::CPPTYPE_MESSAGE:
        if (depth >= 3 || f.message_type() == &kind) continue;
        value = " { " + Blank(*f.message_type(), depth + 1) + "}";
        break;
      case FieldDescriptor::CPPTYPE_STRING: value = ": ''"; break;
      case FieldDescriptor::CPPTYPE_BOOL: value = ": false"; break;
      case FieldDescriptor::CPPTYPE_ENUM: value = ": " + f.enum_type()->value(0)->name(); break;
      default: value = ": 0";
    }
    out += f.name() + value + " ";
  }
  return out;
}

class Complaints : public google::protobuf::io::ErrorCollector {
 public:
  std::string first;
  void AddError(int, int column, const std::string &what) override {
    if (first.empty()) first = what + " (at letter " + std::to_string(column + 1) + ")";
  }
};
}  // namespace

std::string Talk::Tell(const std::string &said) {
  std::string topic, type, text;
  for (const Word &w : Words(said)) {
    if (w.key == "topic") topic = w.text;
    else if (w.key == "type") type = w.text;
    else if (w.key == "message") text = w.text;
    else throw std::runtime_error("publish takes topic, type and message, not " + w.key);
  }
  if (type.empty()) {
    if (!topic.empty()) throw std::runtime_error("say also what kind of message, such as type=gz.msgs.Twist");
    std::vector<std::string> all;
    gz::msgs::Factory::Types(all);
    std::sort(all.begin(), all.end());
    std::string out = "types=\"";
    for (const auto &t : all) out += (out.back() == '"' ? "" : " ") + t;
    return out + '"';
  }
  if (type.find('.') == std::string::npos) type = "gz.msgs." + type;
  const auto message = gz::msgs::Factory::New(type);
  if (!message) throw std::runtime_error("there is no kind of message called " + type);
  if (topic.empty()) {
    std::string blank = Blank(*message->GetDescriptor(), 0);
    while (!blank.empty() && blank.back() == ' ') blank.pop_back();
    return "type=" + type + " message=\"" + blank + '"';
  }
  google::protobuf::TextFormat::Parser parser;
  Complaints wrong;
  parser.RecordErrorsTo(&wrong);
  if (!parser.ParseFromString(text, message.get())) throw std::runtime_error(type + ": " + wrong.first);
  if (!gz::transport::TopicUtils::IsValidTopic(topic)) throw std::runtime_error("\"" + topic + "\" cannot be a topic");
  std::lock_guard lock(mutex_);
  auto &to = publishers_[topic + " " + type];
  if (!to.Valid()) {
    to = node_.Advertise(topic, type);
    if (!to.Valid()) throw std::runtime_error("cannot publish on " + topic);
    // Who listens has to find it first.
    for (int i = 0; i < 40 && !to.HasConnections(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  const bool heard = to.HasConnections();
  if (!to.Publish(*message)) throw std::runtime_error("cannot publish on " + topic);
  return "sent=" + type + " topic=" + topic + " heard=" + (heard ? "yes" : "no");
}

}  // namespace robosim

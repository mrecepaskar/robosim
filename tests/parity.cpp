// Runs a world for some steps, either in robosim or in Gazebo as installed, and tells where everything is at the end and what
// was said on every topic. scripts/parity.py compares the two.
//   parity robosim|gazebo WORLD STEPS [COMMANDS]
// Each line of COMMANDS: STEP|TOPIC|TYPE|TEXT  or  STEP|SERVICE|TYPE -> REPLY|TEXT
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <gz/msgs/Factory.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/Light.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/transport/Node.hh>

#include "robosim/core.h"

namespace {
struct Command {
  int step = 0;
  std::string to, type, reply, text;
};
std::mutex mutex;
struct Heard {
  std::string type, text;
  int count = 0;
};
std::map<std::string, Heard> heard;

// Looks at a server of Gazebo.
class Eye : public gz::sim::System, public gz::sim::ISystemPostUpdate {
 public:
  std::map<std::string, gz::math::Pose3d> places;
  bool look = false;
  void PostUpdate(const gz::sim::UpdateInfo &, const gz::sim::EntityComponentManager &ecm) override {
    if (!look) return;
    places.clear();
    ecm.Each<gz::sim::components::Link>([&](const gz::sim::Entity &id, const auto *) {
      places[gz::sim::removeParentScope(gz::sim::scopedName(id, ecm, "/", false), "/")] = gz::sim::worldPose(id, ecm);
      return true;
    });
  }
};

void Do(gz::transport::Node &node, const Command &c, std::map<std::string, gz::transport::Node::Publisher> &out) {
  auto message = gz::msgs::Factory::New(c.type, c.text);
  if (!message) {
    std::fprintf(stderr, "bad command: %s\n", c.text.c_str());
    std::exit(2);
  }
  if (c.reply.empty()) {
    auto &to = out[c.to];
    if (!to) to = node.Advertise(c.to, message->GetTypeName());
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    to.Publish(*message);
  } else {
    auto answer = gz::msgs::Factory::New(c.reply);
    std::string bytes, back;
    bool ok = false;
    message->SerializeToString(&bytes);
    const bool there = node.RequestRaw(c.to, bytes, message->GetTypeName(), answer->GetTypeName(), 3000, back, ok);
    if (!there || !ok) std::printf("unanswered %s\n", c.to.c_str());
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(120));
}

void ListenToAll(gz::transport::Node &node) {
  std::vector<std::string> topics;
  node.TopicList(topics);
  for (const auto &topic : topics) {
    std::vector<gz::transport::MessagePublisher> from, to;
    node.TopicInfo(topic, from, to);
    if (from.empty()) continue;
    {
      std::lock_guard lock(mutex);
      if (heard.count(topic)) continue;
      heard[topic].type = from.front().MsgTypeName();
    }
    node.SubscribeRaw(topic, [topic](const char *data, size_t size, const gz::transport::MessageInfo &info) {
      std::lock_guard lock(mutex);
      auto &h = heard[topic];
      ++h.count, h.type = info.Type();
      if (size < 20000) h.text.assign(data, size);
    });
  }
}
}  // namespace

int main(int argc, char **argv) {
  if (argc < 4) return 2;
  const bool ours = std::string(argv[1]) == "robosim";
  const int steps = std::atoi(argv[3]);
  std::vector<Command> commands;
  if (argc > 4) {
    std::ifstream in(argv[4]);
    for (std::string line; std::getline(in, line);) {
      std::istringstream part(line);
      Command c;
      std::string step;
      std::getline(part, step, '|'), std::getline(part, c.to, '|'), std::getline(part, c.type, '|'), std::getline(part, c.text);
      if (step.empty()) continue;
      c.step = std::atoi(step.c_str());
      if (const size_t at = c.type.find("->"); at != std::string::npos) c.reply = c.type.substr(at + 2), c.type.resize(at);
      commands.push_back(c);
    }
  }
  gz::transport::Node node;
  std::map<std::string, gz::transport::Node::Publisher> out;
  std::map<std::string, gz::math::Pose3d> places;
  auto eye = std::make_shared<Eye>();
  std::unique_ptr<gz::sim::Server> server;
  rs_world *world = nullptr;
  char err[2048] = "";
  if (ours) {
    rs_config config{RS_ABI_VERSION, argv[2], ROBOSIM_SERVER_CONFIG, nullptr};
    world = rs_open(&config, err, sizeof err);
    if (!world) return std::printf("error %s\n", err), 1;
  } else {
    gz::sim::ServerConfig config;
    config.SetSdfFile(argv[2]);
    server = std::make_unique<gz::sim::Server>(config);
    server->AddSystem(eye);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  ListenToAll(node);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  int done = 0;
  const auto run = [&](int to) {
    // Not too fast for those who listen.
    while (done < to) {
      const int some = std::min(to - done, 100);
      if (ours) rs_step(world, some);
      else server->Run(true, some, false);
      done += some;
      if (done == 100 || done == steps) ListenToAll(node);
      std::this_thread::sleep_for(std::chrono::milliseconds(3));
    }
  };
  for (const auto &c : commands) run(c.step), Do(node, c, out);
  run(steps - 1);
  eye->look = true;
  run(steps);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  if (ours) {
    std::vector<rs_entity> entities(rs_entities(world, nullptr, 0));
    rs_entities(world, entities.data(), entities.size());
    std::vector<rs_entity_pose> poses(rs_poses(world, nullptr, 0, nullptr));
    rs_poses(world, poses.data(), poses.size(), nullptr);
    std::map<rs_id, const rs_entity *> known;
    for (const auto &e : entities) known[e.id] = &e;
    std::map<rs_id, rs_pose> at;
    for (const auto &p : poses) at[p.id] = p.pose;
    for (const auto &e : entities) {
      if (e.kind != RS_LINK) continue;
      std::string name = e.name;
      for (rs_id up = e.parent; up && known.count(up); up = known[up]->parent) name = std::string(known[up]->name) + "/" + name;
      const auto &p = at[e.id];
      places[name] = {{p.p[0], p.p[1], p.p[2]}, {p.q[0], p.q[1], p.q[2], p.q[3]}};
    }
  } else {
    for (const auto &[name, p] : eye->places) places[name] = p;
  }
  std::printf("time %.6f\n", ours ? rs_sim_time_ns(world) * 1e-9 : done * 1.0);
  for (const auto &[name, p] : places)
    std::printf("link|%s|%.6f %.6f %.6f %.6f %.6f %.6f %.6f\n", name.c_str(), p.Pos().X(), p.Pos().Y(), p.Pos().Z(), p.Rot().W(), p.Rot().X(), p.Rot().Y(), p.Rot().Z());
  std::lock_guard lock(mutex);
  for (const auto &[topic, h] : heard) {
    std::string text;
    if (auto message = gz::msgs::Factory::New(h.type); message && !h.text.empty() && message->ParseFromString(h.text)) text = message->ShortDebugString();
    std::printf("topic|%s|%s|%d|%s\n", topic.c_str(), h.type.c_str(), h.count, text.c_str());
  }
  std::fflush(stdout);
  std::_Exit(0);
}

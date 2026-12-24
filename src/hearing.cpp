#include "hearing.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

#include <gz/common/SystemPaths.hh>
#include <gz/common/Util.hh>
#include <gz/msgs/float_v.pb.h>
#include <gz/msgs/plugin_v.pb.h>
#include <gz/sim/Util.hh>
#include <gz/sim/components/ChildLinkName.hh>
#include <gz/sim/components/CustomSensor.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointAxis.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Static.hh>
#include <gz/sim/components/SystemPluginInfo.hh>
#include <gz/sim/components/World.hh>
#include <gz/transport/Node.hh>
#include <gz/transport/TopicUtils.hh>
#include <sdf/Model.hh>
#include <sdf/Link.hh>
#include <sdf/Sensor.hh>
#include <sdf/World.hh>

#include "messages.hpp"
#include "ray_sensors.hpp"
#include "words.hpp"

namespace robosim {
namespace {
using namespace gz::sim;
using Clock = std::chrono::steady_clock;

Point ToPoint(const gz::math::Vector3d &v) { return {v.X(), v.Y(), v.Z()}; }

// The text of <NAME>...</NAME>.
std::string Inside(const std::string &xml, const std::string &name) {
  const size_t from = xml.find('<' + name);
  if (from == std::string::npos) return "";
  const size_t begin = xml.find('>', from), end = xml.find("</" + name, from);
  if (begin == std::string::npos || end == std::string::npos || end < begin) return "";
  std::string text = xml.substr(begin + 1, end - begin - 1);
  text.erase(0, text.find_first_not_of(" \t\r\n")), text.erase(text.find_last_not_of(" \t\r\n") + 1);
  return text;
}
double NumberIn(const std::string &xml, const std::string &name, double usual) {
  const std::string text = Inside(xml, name);
  char *end = nullptr;
  const double v = std::strtod(text.c_str(), &end);
  return text.empty() || end == text.c_str() ? usual : v;
}

struct WavWriter {
  std::ofstream out;
  uint32_t samples = 0, rate;
  WavWriter(const std::string &file, uint32_t rate_) : out(file, std::ios::binary), rate(rate_) {
    if (!out) throw std::runtime_error("sound: cannot write " + file);
    Head();
  }
  void Head() {
    char h[44] = "RIFF";
    const uint32_t data = samples * 2, all = data + 36, sixteen = 16, bytes = rate * 2;
    const uint16_t one = 1, two = 2, bits = 16;
    std::memcpy(h + 4, &all, 4), std::memcpy(h + 8, "WAVEfmt ", 8), std::memcpy(h + 16, &sixteen, 4), std::memcpy(h + 20, &one, 2), std::memcpy(h + 22, &one, 2);
    std::memcpy(h + 24, &rate, 4), std::memcpy(h + 28, &bytes, 4), std::memcpy(h + 32, &two, 2), std::memcpy(h + 34, &bits, 2), std::memcpy(h + 36, "data", 4), std::memcpy(h + 40, &data, 4);
    out.seekp(0), out.write(h, 44), out.seekp(0, std::ios::end);
  }
  void Write(const std::vector<float> &pascal, double full) {
    for (const float p : pascal) {
      const auto v = static_cast<int16_t>(std::clamp(p / full, -1.0, 1.0) * 32767);
      out.write(reinterpret_cast<const char *>(&v), 2);
    }
    samples += static_cast<uint32_t>(pascal.size());
    if (samples % rate < pascal.size()) Head(), out.flush();  // the file is whole when the program ends suddenly
  }
  ~WavWriter() { Head(); }
};

// The settings of one sound that somebody gave to a thing.
struct Wish {
  std::string model;
  SoundSource sound;
  std::string kind, file;
  std::string Words() const {
    std::ostringstream out;
    out << "model=" << Quoted(model) << " kind=" << kind;
    if (!file.empty()) out << " file=" << Quoted(file);
    if (sound.level != 0) out << " level=" << sound.level;
    if (sound.pitch != 1) out << " pitch=" << sound.pitch;
    if (!sound.loop) out << " loop=no";
    return out.str();
  }
};

Wish ReadWish(const std::vector<Word> &words, const std::string &folder) {
  Wish w;
  for (const Word &word : words) {
    if (word.key == "model") w.model = word.text;
    else if (word.key == "kind") w.kind = word.text;
    else if (word.key == "file" || word.key == "uri") w.file = word.text;
    else if (word.key == "level") w.sound.level = word.Number(-60, 160);
    else if (word.key == "pitch") w.sound.pitch = word.Number(0.05, 20);
    else if (word.key == "loop") w.sound.loop = word.Yes();
    else throw std::runtime_error("sound: there is no " + word.key);
  }
  if (w.kind.empty()) w.kind = w.file.empty() ? "" : "file";
  if (w.kind.empty()) throw std::runtime_error("sound: kind=... or file=... is missing");
  if (w.kind == "none" || w.kind == "auto") return w;
  w.sound.kind = SoundNamed(w.kind);
  if (w.sound.kind == SoundSource::kFile) {
    if (w.file.empty()) throw std::runtime_error("sound: file=... is missing");
    std::string found = gz::common::findFile(w.file);
    if (found.empty() && std::filesystem::exists(folder + "/" + w.file)) found = folder + "/" + w.file;
    if (found.empty()) throw std::runtime_error("sound: there is no file " + w.file);
    w.sound.file = ReadWav(found);
  }
  return w;
}
}  // namespace

struct Hearing::Impl {
  explicit Impl(Outside o) : outside(std::move(o)) {}
  Outside outside;

  // Something that sounds.
  struct Thing {
    SoundSource sound;
    Entity at = kNullEntity, model = kNullEntity, joint = kNullEntity;  // `at` moves with it; the model gives the speed
    gz::math::Pose3d offset;
    gz::math::Vector3d axis = gz::math::Vector3d::UnitZ;
    double slowdown = 1;
  };
  struct Body {
    std::string name;
    double mass = 1;
    bool still = false, drives = false;
    gz::math::Vector3d place, velocity;
    double speed = 0, load = 0;
    bool known = false;
    uint32_t strikes = 0;
    double strength = 0;
    double struck = -10;  // time
  };
  struct Microphone {
    Entity id;
    std::string name, frame;
    gz::transport::Node::Publisher to;
    double rate = 16000, period = 0.02, noise = 30, most = 120;
    Ear ear;
    std::vector<float> fine;     // of the field, not yet thinned out
    std::vector<double> window;  // the low pass before that
    std::vector<float> ready;
    double start = 0;            // time of the first of them
    std::shared_ptr<WavWriter> file;
    std::string file_name;
    uint64_t random = 88172645463325252u;
    gz::math::Vector3d place;
    bool known = false;
  };

  std::vector<Thing> things;
  std::map<Entity, Body> bodies;
  std::vector<std::shared_ptr<Microphone>> microphones;
  gz::transport::Node node;
  SoundField field;  // in the time of the simulation
  double owed = 0;   // samples that it still has to make
  int64_t last_ns = -1;

  // For the person.
  std::mutex mutex;  // guards what follows, and wishes
  std::vector<SoundSource> now;
  Weathering weather;
  Point head{};
  Clock::time_point heard{};
  double volume = 1;
  bool on = true, quiet = true;  // quiet: the simulation stands still
  Clock::time_point stepped{};
  std::vector<Wish> wishes;
  bool changed = false, reread = false, first = true;
  std::string folder;
  std::vector<std::pair<std::string, std::string>> recordings;  // asked: file, microphone
  std::vector<std::string> stops;
  std::string names, ears;  // to tell

  std::mutex field_mutex;
  SoundField person;
  Ear left, right;
  double fade = 0;
};

Hearing::Hearing(Outside outside) : impl_(std::make_unique<Impl>(std::move(outside))) { impl_->left.seed = 11, impl_->right.seed = 12; }
Hearing::~Hearing() = default;

void Hearing::ReadScene(const EntityComponentManager &ecm) {
  Impl &m = *impl_;
  const Entity world = worldEntity(ecm);
  std::vector<Wish> wishes;
  {
    std::lock_guard lock(m.mutex);
    if (m.first) {
      m.first = false;
      const auto *all = ecm.Component<components::WorldSdf>(world);
      if (all) m.folder = std::filesystem::path(all->Data().Element() ? all->Data().Element()->FilePath() : "").parent_path().string();
      const auto root = all ? all->Data().Element() : nullptr;
      if (root && root->HasElement("robosim:sound"))
        for (auto e = root->FindElement("robosim:sound"); e; e = e->GetNextElement("robosim:sound")) {
          std::vector<Word> words;
          for (size_t i = 0; i < e->GetAttributeCount(); ++i) words.push_back({e->GetAttribute(static_cast<unsigned>(i))->GetKey(), e->GetAttribute(static_cast<unsigned>(i))->GetAsString()});
          try {
            m.wishes.push_back(ReadWish(words, m.folder));
          } catch (const std::exception &error) {
            std::fprintf(stderr, "[robosim] %s\n", error.what());
          }
        }
    }
    wishes = m.wishes;
  }
  const auto old = std::move(m.bodies);
  m.bodies.clear(), m.things.clear();
  const auto name_of = [&](Entity id) {
    const auto *n = ecm.Component<components::Name>(id);
    return n ? n->Data() : std::string();
  };
  ecm.Each<components::Model, components::ParentEntity>([&](const Entity &id, const auto *, const auto *parent) {
    if (parent->Data() != world) return true;
    Impl::Body b;
    if (const auto at = old.find(id); at != old.end()) b = at->second;
    b.name = name_of(id), b.mass = 0, b.drives = false;
    const auto *still = ecm.Component<components::Static>(id);
    b.still = still && still->Data();
    m.bodies[id] = b;
    return true;
  });
  ecm.Each<components::Link, components::Inertial>([&](const Entity &id, const auto *, const auto *inertial) {
    if (const auto at = m.bodies.find(topLevelModel(id, ecm)); at != m.bodies.end()) at->second.mass += inertial->Data().MassMatrix().Mass();
    return true;
  });
  // What its plugins say about propellers and wheels.
  ecm.Each<components::Model, components::SystemPluginInfo>([&](const Entity &id, const auto *, const auto *plugins) {
    const Entity top = topLevelModel(id, ecm);
    const auto body = m.bodies.find(top);
    if (body == m.bodies.end()) return true;
    for (const auto &p : plugins->Data().plugins()) {
      const std::string &name = p.name(), &xml = p.innerxml();
      if (name.find("MulticopterMotorModel") != std::string::npos) {
        const std::string joint = Inside(xml, "jointName");
        Entity found = kNullEntity;
        for (const Entity e : entitiesFromScopedName(joint, ecm, id))
          if (ecm.Component<components::Joint>(e)) found = e;
        if (found == kNullEntity) continue;
        Impl::Thing t;
        t.joint = found, t.model = top, t.at = found;
        if (const auto *child = ecm.Component<components::ChildLinkName>(found))
          if (const Entity link = ecm.EntityByComponents(components::Link(), components::Name(child->Data()), components::ParentEntity(ecm.ParentEntity(found))); link != kNullEntity) t.at = link;
        t.slowdown = NumberIn(xml, "rotorVelocitySlowdownSim", 10);
        t.sound.kind = SoundSource::kRotor, t.sound.key = found, t.sound.size = RotorSize(NumberIn(xml, "motorConstant", 8.54858e-06));
        if (const auto *axis = ecm.Component<components::JointAxis>(found)) t.axis = axis->Data().Xyz();
        m.things.push_back(t);
      } else if (!body->second.drives && !body->second.still &&
                 (name.find("DiffDrive") != std::string::npos || name.find("AckermannSteering") != std::string::npos || name.find("MecanumDrive") != std::string::npos || name.find("TrackedVehicle") != std::string::npos)) {
        body->second.drives = true;
        Impl::Thing t;
        t.at = t.model = top;
        t.sound.key = top * 16 + 1, t.sound.kind = body->second.mass > 400 ? SoundSource::kEngine : SoundSource::kMotor;
        if (t.sound.kind == SoundSource::kMotor) t.sound.level = 10 * std::log10(std::max(body->second.mass, 0.2) / 20);
        m.things.push_back(t);
      }
    }
    return true;
  });
  // What the models say themselves.
  uint64_t count = 0;
  const auto say = [&](const sdf::ElementPtr &e, Entity at, Entity top, const std::string &folder) {
    if (!e) return;
    const auto add = [&](const std::vector<Word> &words, const gz::math::Pose3d &pose) {
      try {
        const Wish w = ReadWish(words, folder);
        Impl::Thing t;
        t.sound = w.sound, t.at = at, t.model = top, t.offset = pose;
        t.sound.key = (at << 8) + (1ull << 40) + count++ % 256;
        if (w.kind == "none") {
          for (auto it = m.things.begin(); it != m.things.end();) it = it->model == top ? m.things.erase(it) : std::next(it);
          return;
        }
        m.things.push_back(t);
      } catch (const std::exception &error) {
        std::fprintf(stderr, "[robosim] %s: %s\n", name_of(top).c_str(), error.what());
      }
    };
    if (e->HasElement("robosim:sound"))
      for (auto s = e->FindElement("robosim:sound"); s; s = s->GetNextElement("robosim:sound")) {
        std::vector<Word> words;
        for (size_t i = 0; i < s->GetAttributeCount(); ++i) words.push_back({s->GetAttribute(static_cast<unsigned>(i))->GetKey(), s->GetAttribute(static_cast<unsigned>(i))->GetAsString()});
        add(words, {});
      }
    if (e->GetName() == "link" && e->HasElement("audio_source"))
      for (auto s = e->FindElement("audio_source"); s; s = s->GetNextElement("audio_source")) {
        const double gain = s->Get<double>("gain", 1.0).first;
        add({{"file", asFullPath(s->Get<std::string>("uri"), s->FilePath())}, {"pitch", std::to_string(s->Get<double>("pitch", 1.0).first)},
             {"level", std::to_string(80 + 20 * std::log10(std::max(gain, 1e-3)))}, {"loop", s->Get<bool>("loop", false).first ? "yes" : "no"}},
            s->Get<gz::math::Pose3d>("pose", gz::math::Pose3d::Zero).first);
      }
  };
  ecm.Each<components::Model, components::ModelSdf>([&](const Entity &id, const auto *, const auto *model) {
    const Entity top = topLevelModel(id, ecm);
    if (!m.bodies.count(top) || !model->Data().Element()) return true;
    const std::string folder = std::filesystem::path(model->Data().Element()->FilePath()).parent_path().string();
    say(model->Data().Element(), id, top, folder);
    for (uint64_t i = 0; i < model->Data().LinkCount(); ++i)
      if (const auto *l = model->Data().LinkByIndex(i)) say(l->Element(), ecm.EntityByComponents(components::Link(), components::ParentEntity(id), components::Name(l->Name())), top, folder);
    return true;
  });
  for (const Wish &w : wishes)
    for (const auto &[id, b] : m.bodies)
      if (b.name == w.model) {
        if (w.kind == "auto") continue;
        for (auto it = m.things.begin(); it != m.things.end();) it = it->model == id ? m.things.erase(it) : std::next(it);
        if (w.kind == "none") continue;
        Impl::Thing t;
        t.sound = w.sound, t.at = t.model = id, t.sound.key = (id << 8) + (1ull << 41) + static_cast<uint64_t>(&w - wishes.data()) % 256;
        t.sound.strikes = w.sound.strikes;
        m.things.push_back(t);
      }

  // Microphones keep their publishers.
  const auto known = std::move(m.microphones);
  m.microphones.clear();
  std::string ears;
  ecm.Each<components::CustomSensor>([&](const Entity &id, const auto *sensor) {
    if (!IsCustom(sensor->Data(), "microphone")) return true;
    for (const auto &k : known)
      if (k->id == id) {
        m.microphones.push_back(k), ears += (ears.empty() ? "" : " ") + k->name;
        return true;
      }
    try {
      auto mic = std::make_shared<Impl::Microphone>();
      mic->id = id;
      const std::string scope = scopedName(id, ecm, "/");
      const size_t at = scope.find("model/"), from = at == std::string::npos ? 0 : at + 6;
      mic->name = scope.substr(from, scope.find('/', from) - from) + '/' + scope.substr(scope.rfind('/') + 1);
      mic->frame = SensorFrame(sensor->Data(), mic->name);
      if (const auto e = sensor->Data().Element(); e && e->HasElement("robosim:microphone")) {
        const auto s = e->FindElement("robosim:microphone");
        for (size_t i = 0; i < s->GetAttributeCount(); ++i) {
          const Word w{s->GetAttribute(static_cast<unsigned>(i))->GetKey(), s->GetAttribute(static_cast<unsigned>(i))->GetAsString()};
          if (w.key == "rate") mic->rate = w.Number(8000, 48000);
          else if (w.key == "noise") mic->noise = w.Number(-20, 100);
          else if (w.key == "loudest") mic->most = w.Number(60, 200);
          else throw std::runtime_error("a microphone has no setting " + w.key);
        }
      }
      const double thin = kSoundRate / mic->rate;
      if (std::fabs(thin - std::round(thin)) > 1e-9) throw std::runtime_error("the rate of a microphone is 8000, 12000, 16000, 24000 or 48000");
      if (sensor->Data().UpdateRate() > 0) mic->period = 1 / sensor->Data().UpdateRate();
      if (thin > 1) {
        const int half = static_cast<int>(8 * thin);
        double sum = 0;
        for (int i = -half; i <= half; ++i) {
          const double x = 0.92 * i / thin, w = 0.54 + 0.46 * std::cos(M_PI * i / half);
          mic->window.push_back(w * (i ? std::sin(M_PI * x) / (M_PI * x) : 1)), sum += mic->window.back();
        }
        for (double &w : mic->window) w /= sum;
      } else mic->window = {1};
      mic->ear.seed = id;
      std::string topic = gz::transport::TopicUtils::AsValidTopic(sensor->Data().Topic().empty() ? scope + "/audio" : sensor->Data().Topic());
      if (topic.empty()) throw std::runtime_error("not a valid topic");
      mic->to = m.node.Advertise<gz::msgs::Float_V>(topic[0] == '/' ? topic : '/' + topic);
      m.microphones.push_back(mic), ears += (ears.empty() ? "" : " ") + mic->name;
    } catch (const std::exception &error) {
      std::fprintf(stderr, "[robosim] a microphone does not work: %s\n", error.what());
    }
    return true;
  });
  std::map<std::string, std::string> each;
  for (const auto &t : m.things) {
    std::string &kinds = each[m.bodies[t.model].name];
    if (kinds.find(NameOf(t.sound.kind)) == std::string::npos) kinds += (kinds.empty() ? "" : "+") + std::string(NameOf(t.sound.kind));
  }
  std::string names;
  for (const auto &[name, kinds] : each) names += (names.empty() ? "" : " ") + name + ":" + kinds;
  std::lock_guard lock(m.mutex);
  m.names = names, m.ears = ears;
}

void Hearing::Update(const UpdateInfo &info, const EntityComponentManager &ecm) {
  Impl &m = *impl_;
  bool reread, person;
  Point head;
  std::vector<std::pair<std::string, std::string>> recordings;
  std::vector<std::string> stops;
  {
    std::lock_guard lock(m.mutex);
    m.quiet = info.paused;
    if (!info.paused) m.stepped = Clock::now();
    reread = m.reread, m.reread = false;
    person = m.on && Clock::now() - m.heard < std::chrono::seconds(1);
    head = m.head;
    recordings.swap(m.recordings), stops.swap(m.stops);
  }
  if (reread) ReadScene(ecm);
  for (const auto &[file, name] : recordings)
    for (const auto &mic : m.microphones)
      if (mic->name == name) try {
          mic->file = std::make_shared<WavWriter>(file, static_cast<uint32_t>(mic->rate)), mic->file_name = file;
        } catch (const std::exception &error) {
          std::fprintf(stderr, "[robosim] %s\n", error.what());
        }
  for (const auto &stop : stops)
    for (const auto &mic : m.microphones)
      if (stop == "all" || stop == mic->file_name || stop == mic->name) mic->file.reset(), mic->file_name.clear();
  if (info.paused) return;
  const int64_t time = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
  if (time < m.last_ns) {
    m.field.Clear(), m.last_ns = -1, m.owed = 0;
    for (auto &[id, b] : m.bodies) b.known = false, b.struck = -10;
    for (auto &mic : m.microphones) mic->fine.clear(), mic->ready.clear();
  }
  bool machine = false;
  for (const auto &mic : m.microphones) machine |= mic->file || mic->to.HasConnections();
  if (!machine && !person) {
    m.last_ns = -1;
    return;
  }
  // The sources change slowly against a step of the physics.
  const double passed = m.last_ns < 0 ? 0 : (time - m.last_ns) * 1e-9;
  if (m.last_ns >= 0 && passed < 0.0099) return;
  m.last_ns = time;
  const double seconds = time * 1e-9;

  std::vector<SoundSource> sources;
  for (auto &[id, b] : m.bodies) {
    if (b.still) continue;
    const auto place = worldPose(id, ecm).Pos();
    if (b.known && passed > 0) {
      const auto velocity = (place - b.place) / passed;
      const double jump = (velocity - b.velocity).Length();
      if (velocity.Length() < 150) {
        const double speed = velocity.Length();
        b.load += (std::clamp((speed - b.speed) / passed / 2.5 + speed / 60, 0.0, 1.0) - b.load) * 0.1;
        b.speed += (speed - b.speed) * 0.3;
        if (jump > 0.6 && jump < 100 && seconds - b.struck > 0.12) ++b.strikes, b.strength = jump, b.struck = seconds;
        b.velocity = velocity;
      } else b.velocity = {};
    }
    b.place = place, b.known = true;
    if (seconds - b.struck < 2) {
      SoundSource s;
      s.kind = SoundSource::kThud, s.key = id * 16 + 3, s.at = ToPoint(place), s.size = b.mass, s.strikes = b.strikes;
      s.level = 74 + 20 * std::log10(b.strength) + 8 * std::log10(std::max(b.mass, 0.01));
      sources.push_back(s);
    }
  }
  for (Impl::Thing &t : m.things) {
    const auto pose = worldPose(t.at, ecm) * t.offset;
    SoundSource s = t.sound;
    s.at = ToPoint(pose.Pos());
    if (t.joint != kNullEntity) {
      double speed = 0;
      if (const auto *v = ecm.Component<components::JointVelocity>(t.joint); v && !v->Data().empty()) speed = v->Data()[0];
      else if (const auto *c = ecm.Component<components::JointVelocityCmd>(t.joint); c && !c->Data().empty()) speed = c->Data()[0];
      s.speed = std::fabs(speed) * t.slowdown;
      const auto axis = pose.Rot().RotateVector(t.axis);
      s.axis = ToPoint(axis);
    } else if (s.kind == SoundSource::kEngine || s.kind == SoundSource::kMotor) {
      s.speed = m.bodies[t.model].speed, s.load = m.bodies[t.model].load;
    }
    sources.push_back(s);
  }
  if (person) {
    const Weathering weather = m.outside(head, {});
    std::lock_guard lock(m.mutex);
    m.now = sources, m.weather = weather;
  }
  if (!machine) return;
  m.owed += passed * kSoundRate;
  const auto count = static_cast<size_t>(std::clamp(m.owed, 0.0, 48000.0));
  m.owed -= static_cast<double>(count);
  if (!count) return;
  m.field.Run(sources, count, false);
  for (const auto &mic : m.microphones) {
    if (!mic->file && !mic->to.HasConnections()) {
      mic->known = false, mic->fine.clear(), mic->ready.clear();
      continue;
    }
    const auto place = worldPose(mic->id, ecm).Pos();
    mic->ear.at = ToPoint(place);
    const auto velocity = mic->known && passed > 0 ? (place - mic->place) / passed : gz::math::Vector3d::Zero;
    if (!mic->known) mic->start = seconds - static_cast<double>(count) / kSoundRate;
    mic->place = place, mic->known = true;
    const size_t before = mic->fine.size();
    mic->fine.resize(before + count);
    m.field.Hear(mic->ear, m.outside(mic->ear.at, ToPoint(velocity)), mic->fine.data() + before, count);
    // Fewer samples a second, without what is too high for them.
    const auto thin = static_cast<size_t>(std::lround(kSoundRate / mic->rate));
    const double own = 20e-6 * std::pow(10, mic->noise / 20), most = 20e-6 * std::pow(10, mic->most / 20) * std::sqrt(2.0);
    size_t at = 0;
    for (; at + mic->window.size() <= mic->fine.size(); at += thin) {
      double sum = 0;
      for (size_t i = 0; i < mic->window.size(); ++i) sum += mic->window[i] * mic->fine[at + i];
      auto &x = mic->random;
      x ^= x << 13, x ^= x >> 7, x ^= x << 17;
      sum += own * 1.732 * static_cast<double>(static_cast<int64_t>(x)) * 0x1p-63;
      mic->ready.push_back(static_cast<float>(std::clamp(sum, -most, most)));
    }
    mic->fine.erase(mic->fine.begin(), mic->fine.begin() + static_cast<std::ptrdiff_t>(std::min(at, mic->fine.size())));
    const auto piece = static_cast<size_t>(std::max(std::lround(mic->period * mic->rate), 1l));
    while (mic->ready.size() >= piece) {
      const std::vector<float> part(mic->ready.begin(), mic->ready.begin() + static_cast<std::ptrdiff_t>(piece));
      mic->ready.erase(mic->ready.begin(), mic->ready.begin() + static_cast<std::ptrdiff_t>(piece));
      if (mic->to.HasConnections()) {
        gz::msgs::Float_V out;
        SetTime(out.mutable_header(), std::llround(mic->start * 1e9));
        SetField(out.mutable_header(), "frame_id", mic->frame), SetField(out.mutable_header(), "rate", std::to_string(static_cast<int>(mic->rate)));
        out.mutable_data()->Add(part.begin(), part.end());
        mic->to.Publish(out);
      }
      if (mic->file) mic->file->Write(part, most / 4);
      mic->start += static_cast<double>(piece) / mic->rate;
    }
  }
}

void Hearing::Listen(const rs_pose &pose, float *stereo, size_t frames) {
  Impl &m = *impl_;
  std::vector<SoundSource> sources;
  Weathering weather;
  double volume;
  bool quiet;
  {
    std::lock_guard lock(m.mutex);
    const auto now = Clock::now();
    const bool fresh = now - m.heard < std::chrono::seconds(1);
    m.head = {pose.p[0], pose.p[1], pose.p[2]}, m.heard = now;
    quiet = !fresh || m.quiet || !m.on || now - m.stepped > std::chrono::milliseconds(500);
    sources = m.now, weather = m.weather, volume = m.volume;
  }
  std::lock_guard lock(m.field_mutex);
  if (quiet && m.fade <= 0) {
    std::fill(stereo, stereo + 2 * frames, 0.f);
    return;
  }
  const auto turn = RotationOf(pose.q);
  const Vec3 side = Rotate(turn, {0, 1, 0});
  for (size_t done = 0; done < frames;) {
    const size_t count = std::min<size_t>(frames - done, 480);
    m.person.Run(sources, count, true);
    float ears[2][480];
    for (int e = 0; e < 2; ++e) {
      Ear &ear = e ? m.right : m.left;
      for (int k = 0; k < 3; ++k) ear.at[k] = pose.p[k] + (e ? -0.09 : 0.09) * side[k];
      m.person.Hear(ear, weather, ears[e], count);
    }
    // The head stands between the ears: a sound from one side is softer at the other.
    Vec3 to{};
    double all = 1e-9;
    for (const SoundSource &s : sources) {
      const Vec3 d{s.at[0] - pose.p[0], s.at[1] - pose.p[1], s.at[2] - pose.p[2]};
      const double r = std::max(std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]), 0.1), w = std::pow(10, (s.kind == SoundSource::kRotor ? RotorLevel(s.speed, s.size) : 70) / 10) / (r * r);
      for (int k = 0; k < 3; ++k) to[k] += w * d[k] / r;
      all += w;
    }
    const double from_left = (to[0] * side[0] + to[1] * side[1] + to[2] * side[2]) / all;
    for (size_t i = 0; i < count; ++i) {
      m.fade = std::clamp(m.fade + (quiet ? -1 : 1) / 4800.0, 0.0, 1.0);
      const double gain = 8 * volume * m.fade;
      stereo[2 * (done + i)] = static_cast<float>(std::tanh(gain * (1 + 0.35 * std::min(from_left, 0.0)) * ears[0][i]));
      stereo[2 * (done + i) + 1] = static_cast<float>(std::tanh(gain * (1 - 0.35 * std::max(from_left, 0.0)) * ears[1][i]));
    }
    done += count;
  }
}

std::string Hearing::Tell(const std::string &text) {
  Impl &m = *impl_;
  std::vector<Word> about;
  std::string record, microphone;
  std::lock_guard lock(m.mutex);
  double volume = m.volume;
  bool on = m.on;
  std::vector<std::string> stops;
  for (const Word &w : Words(text)) {
    if (w.key == "volume") volume = w.Number(0, 10);
    else if (w.key == "on") on = w.Yes();
    else if (w.key == "record") record = w.text;
    else if (w.key == "microphone") microphone = w.text;
    else if (w.key == "stop") stops.push_back(w.text.empty() ? "all" : w.text);
    else about.push_back(w);
  }
  if (!about.empty()) {
    Wish wish = ReadWish(about, m.folder);
    if (wish.model.empty()) throw std::runtime_error("sound: model=... is missing");
    const auto old = std::find_if(m.wishes.begin(), m.wishes.end(), [&](const Wish &w) { return w.model == wish.model; });
    if (old != m.wishes.end()) wish.sound.strikes = old->sound.strikes + 1, m.wishes.erase(old);
    else wish.sound.strikes = 1;
    m.wishes.push_back(wish);
    m.changed = m.reread = true;
  }
  if (!record.empty()) {
    std::istringstream names(m.ears);
    std::string found;
    for (std::string n; names >> n;)
      if (n == microphone || microphone.empty() || n.rfind(microphone + "/", 0) == 0) found = n;
    if (found.empty()) throw std::runtime_error("sound: there is no microphone " + microphone + (m.ears.empty() ? "; this world has none" : "; there are: " + m.ears));
    if (record.rfind("~/", 0) == 0)
      if (const char *home = std::getenv("HOME")) record = home + record.substr(1);
    if (std::filesystem::exists(record)) throw std::runtime_error("sound: " + record + " exists already");
    if (record.size() < 5 || record.substr(record.size() - 4) != ".wav") throw std::runtime_error("sound: the name of the file ends with .wav");
    m.recordings.emplace_back(record, found);
  }
  m.stops.insert(m.stops.end(), stops.begin(), stops.end());
  m.volume = volume, m.on = on;
  std::ostringstream out;
  out << "volume=" << m.volume << " on=" << (m.on ? "yes" : "no") << " sounds=\"" << m.names << "\" microphones=\"" << m.ears << '"';
  return out.str();
}

bool Hearing::Changed(std::vector<std::string> &sounds) {
  std::lock_guard lock(impl_->mutex);
  if (!impl_->changed) return false;
  impl_->changed = false;
  for (const Wish &w : impl_->wishes)
    if (w.kind != "auto") sounds.push_back(w.Words());
  return true;
}

}  // namespace robosim

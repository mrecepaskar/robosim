#include "radios.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

#include <gz/msgs/dataframe.pb.h>
#include <gz/msgs/param_v.pb.h>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/World.hh>
#include <gz/transport/Node.hh>
#include <gz/transport/TopicUtils.hh>
#include <sdf/Model.hh>
#include <sdf/World.hh>

#include "messages.hpp"
#include "radio/ether.hpp"
#include "radio/profiles.hpp"
#include "words.hpp"

namespace robosim {

double KnifeEdge(double height, double before, double after, double wavelength) {
  const double v = height * std::sqrt(2 / wavelength * (1 / std::max(before, 0.1) + 1 / std::max(after, 0.1)));
  if (v < -0.78) return 0;
  return std::max(6.9 + 20 * std::log10(std::sqrt((v - 0.1) * (v - 0.1) + 1) + v - 0.1), 0.0);
}

namespace {
using gz::sim::Entity;
using gz::sim::kNullEntity;

std::string Short(double value) {
  std::ostringstream out;
  out.precision(6);
  out << value;
  return out.str();
}

std::array<double, 3> Three(const Word &w) {
  std::array<double, 3> out{};
  std::string text = w.text;
  std::replace(text.begin(), text.end(), ',', ' ');
  std::istringstream in(text);
  if (!(in >> out[0] >> out[1] >> out[2]) || !std::isfinite(out[0] + out[1] + out[2])) throw std::runtime_error(w.key + " needs three numbers: 0,0,0.1");
  return out;
}
std::string Written(const radio::Vec3 &v) { return Short(v.x) + "," + Short(v.y) + "," + Short(v.z); }

// What of a profile can be set, and within which limits.
struct Knob {
  const char *key;
  double radio::Profile::*value;
  double least, most;
};
constexpr Knob kKnobs[] = {
    {"power", &radio::Profile::tx_power_dbm, -40, 60},          {"legal", &radio::Profile::eirp_limit_dbm, -40, 90},
    {"frequency", &radio::Profile::frequency_mhz, 1, 100000},   {"bandwidth", &radio::Profile::bandwidth_mhz, 0.001, 1000},
    {"bit_rate", &radio::Profile::bit_rate_mbps, 1e-5, 10000},  {"sensitivity", &radio::Profile::sensitivity_dbm, -160, 0},
    {"noise_figure", &radio::Profile::noise_figure_db, 0, 40},  {"capture", &radio::Profile::capture_db, 0, 40},
    {"preamble", &radio::Profile::preamble_us, 0, 1e6},         {"sense", &radio::Profile::sense_dbm, -160, 0},
    {"delay", &radio::Profile::host_delay_ms, 0, 10000},        {"jitter", &radio::Profile::host_jitter_ms, 0, 10000},
    {"relay_beyond", &radio::Profile::relay_beyond_m, 0, 1e6}};
struct Count {
  const char *key;
  int radio::Profile::*value;
  int least, most;
};
constexpr Count kCounts[] = {{"overhead", &radio::Profile::overhead_bytes, 0, 10000}, {"queue", &radio::Profile::queue, 1, 100000}, {"relay_hops", &radio::Profile::relay_hops, 0, 20}};
struct AirKnob {
  const char *key;
  double radio::Environment::*value;
  double least, most;
};
constexpr AirKnob kAir[] = {
    {"exponent", &radio::Environment::path_exponent, 1.5, 6},         {"rice", &radio::Environment::rice_k_db, -20, 100},
    {"shadow", &radio::Environment::shadow_db, 0, 20},                {"shadow_distance", &radio::Environment::shadow_distance, 0.1, 10000},
    {"body_loss", &radio::Environment::body_loss_db, 0, 60},          {"extra_loss", &radio::Environment::extra_loss_db, -20, 100},
    {"noise", &radio::Environment::noise_rise_db, 0, 100},            {"permittivity", &radio::Environment::ground_permittivity, 1, 100},
    {"conductivity", &radio::Environment::ground_conductivity, 0, 10}, {"roughness", &radio::Environment::ground_roughness, 0, 10}};

// Datagrams from and to a program on some port.
class Port {
 public:
  ~Port() { Close(); }
  void Close() {
    if (fd_ >= 0) close(fd_);
    fd_ = -1;
  }
  static sockaddr_in Address(const std::string &text, const char *key) {
    const size_t colon = text.rfind(':');
    const std::string host = colon == std::string::npos ? "127.0.0.1" : text.substr(0, colon), port = colon == std::string::npos ? text : text.substr(colon + 1);
    sockaddr_in out{};
    out.sin_family = AF_INET;
    char *end = nullptr;
    const long number = std::strtol(port.c_str(), &end, 10);
    if (port.empty() || *end || number < 1 || number > 65535 || inet_pton(AF_INET, host == "localhost" ? "127.0.0.1" : host.c_str(), &out.sin_addr) != 1)
      throw std::runtime_error(std::string(key) + " is a port or ADDRESS:PORT, such as 127.0.0.1:14550");
    out.sin_port = htons(static_cast<uint16_t>(number));
    return out;
  }
  void Open(const std::string &listen, const std::string &to) {
    Close();
    known_ = false;
    if (listen.empty() && to.empty()) return;
    sockaddr_in own{};
    own.sin_family = AF_INET, own.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (!listen.empty()) own = Address(listen, "listen");
    if (!to.empty()) {
      peer_ = Address(to, "to"), known_ = fixed_ = true;
      if (listen.empty() && ntohl(peer_.sin_addr.s_addr) >> 24 != 127) own.sin_addr.s_addr = htonl(INADDR_ANY);
    } else {
      fixed_ = false;
    }
    fd_ = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (fd_ < 0 || bind(fd_, reinterpret_cast<sockaddr *>(&own), sizeof own) != 0) {
      const std::string why = std::strerror(errno);
      Close();
      throw std::runtime_error("the port " + (listen.empty() ? to : listen) + " cannot be opened: " + why);
    }
    const int room = 1 << 20;
    setsockopt(fd_, SOL_SOCKET, SO_RCVBUF, &room, sizeof room);
  }
  bool IsOpen() const { return fd_ >= 0; }
  bool Read(std::string &out) {
    char room[65536];
    sockaddr_in from{};
    socklen_t length = sizeof from;
    const ssize_t n = fd_ < 0 ? -1 : recvfrom(fd_, room, sizeof room, 0, reinterpret_cast<sockaddr *>(&from), &length);
    if (n < 0) return false;
    if (!fixed_) peer_ = from, known_ = true;  // it answers to whoever spoke last
    out.assign(room, static_cast<size_t>(n));
    return true;
  }
  void Write(const std::string &data) const {
    if (fd_ >= 0 && known_) sendto(fd_, data.data(), data.size(), MSG_DONTWAIT, reinterpret_cast<const sockaddr *>(&peer_), sizeof peer_);
  }

 private:
  int fd_ = -1;
  sockaddr_in peer_{};
  bool known_ = false, fixed_ = false;
};
}  // namespace

struct Radios::Impl {
  struct One {
    Entity model = kNullEntity, body = kNullEntity;  // null: stands at a place; body: the link that carries it
    std::string of, name = "radio", link, net = "main", type = "esp32c5_6m", address, peer, listen, to;
    bool on = true, airframe = true;
    radio::Profile profile = radio::find_profile("esp32c5_6m");
    radio::Antenna antenna;
    radio::Pose pose;
    uint64_t sent = 0, received = 0;
    double last_power = 0;
    double reach = 30;          // m, for modules that choose rate and power; 0: as far as they can
    double stream_reach = -1;   // how far away the one receiver is, set for this ether
    const radio::Ether *stream_net = nullptr;
    bool reach_first = false;   // every datagram begins with two bytes for the module: its reach in metres, low byte first
    std::shared_ptr<Port> port = std::make_shared<Port>();
    std::shared_ptr<gz::transport::Node> ears;  // ends its subscription with it
    gz::transport::Node::Publisher out, state;
    std::string Full() const { return of.empty() ? name : of + "/" + name; }
    std::string Address() const { return !address.empty() ? address : of.empty() ? name : of; }
    /// Who can hear each other at all.
    std::string Channel() const { return net + "@" + std::to_string(std::llround(profile.frequency_mhz * 1000 / std::max(profile.bandwidth_mhz * 500, 1.0))) + "/" + std::to_string(std::llround(profile.bandwidth_mhz * 1000)); }
  };
  struct Jammer {
    std::string of, name;
    Entity model = kNullEntity;
    radio::Vec3 at{0, 0, 2};
    double power = 30, frequency = 0, bandwidth = 20;
    bool on = true;
    std::optional<radio::Vec3> now;  // where it is, once that is known
  };
  struct Payload {
    std::string data, to, from;
    double since = 0;
    int left = 0;  // forget it afterwards
  };
  struct Net {
    std::vector<size_t> members;  // in all
    std::unique_ptr<radio::Ether> ether;
    std::vector<radio::Interferer> jammers;
    double frequency = 0, bandwidth = 0;
  };
  struct Falling {  // arrived, but still in cables and drivers
    size_t one;
    uint64_t packet;
    double power;
    int hops;
  };
  struct Totals {
    uint64_t weak = 0, collided = 0, busy = 0, dropped = 0, relayed = 0;
    double airtime = 0;
  } before;

  explicit Impl(Look l) : look(std::move(l)) {}
  Look look;
  std::mutex mutex;
  std::vector<One> all;
  std::vector<Jammer> jammers;
  radio::Environment air;
  bool walls = true, dirty = true, world_read = false, changed = false, air_set = false;
  double wall_loss = 10;
  std::map<std::string, Net> nets;
  std::map<std::string, Entity> models;
  std::set<Entity> carriers;  // their own bodies are in `body_loss`
  std::unordered_map<uint64_t, Payload> packets;
  std::multimap<double, Falling> falling;
  uint64_t number = 0;
  std::vector<std::pair<std::string, gz::msgs::Dataframe>> asked;  // by the full name of the radio
  std::mutex asked_mutex;
  gz::transport::Node node;
  double now = 0, next_state = 0, began = 0;

  // ---- what stands in the way
  struct Blocked {
    double loss = 0;
    int walls = 0;
    double leaves = 0;  // m
    double since = -1;
  };
  using Key = std::array<int, 7>;
  struct KeyHash {
    size_t operator()(const Key &k) const {
      size_t h = 1469598103934665603ull;
      for (int v : k) h = (h ^ static_cast<size_t>(static_cast<uint32_t>(v))) * 1099511628211ull;
      return h;
    }
  };
  std::unordered_map<Key, Blocked, KeyHash> seen;
  std::map<std::array<int, 3>, std::pair<double, double>> levels;

  bool Clear(const radio::Vec3 &a, const radio::Vec3 &b) const {
    const radio::Vec3 d = b - a;
    const double far = d.norm();
    if (far < 1e-3) return true;
    const double from[3] = {a.x, a.y, a.z}, way[3] = {d.x / far, d.y / far, d.z / far};
    return !std::isfinite(look(from, way, 0, far, false, carriers).range);
  }
  const Blocked &Between(radio::Vec3 a, radio::Vec3 b, double wavelength) {
    // The same both ways, and not looked at anew before somebody has moved or a second is over.
    if (std::tie(b.x, b.y, b.z) < std::tie(a.x, a.y, a.z)) std::swap(a, b);
    const auto half = [](double v) { return static_cast<int>(std::floor(v * 2)); };
    if (seen.size() > 50000) seen.clear();
    Blocked &out = seen[{half(a.x), half(a.y), half(a.z), half(b.x), half(b.y), half(b.z), static_cast<int>(wavelength * 1e4)}];
    if (out.since >= 0 && now >= out.since && now - out.since < 1) return out;
    out = {};
    out.since = now;
    const radio::Vec3 d = b - a;
    const double far = d.norm();
    if (far < 0.05) return out;
    const double from[3] = {a.x, a.y, a.z}, way[3] = {d.x / far, d.y / far, d.z / far};
    bool earth = false;
    double first = 0, last = 0;
    for (double near = 0; out.walls < 30;) {
      const Hit hit = look(from, way, near, far, false, carriers);
      if (!std::isfinite(hit.range)) break;
      if (!out.walls++) first = hit.range;
      last = hit.range, earth |= hit.earth, near = hit.range + 0.02;
    }
    // Through a crown: the early formula of the ITU, 0.2 f^0.3 d^0.6 (MHz, m).
    double leaf_first = -1, leaf_last = 0;
    int leaf_hits = 0;
    for (double near = 0; leaf_hits < 60;) {
      const Hit hit = look(from, way, near, far, true, carriers);
      if (!std::isfinite(hit.range)) break;
      ++leaf_hits;
      if (leaf_first < 0) leaf_first = hit.range;
      // Two trees with a gap between them are two.
      if (hit.range - leaf_last > 6 && leaf_hits > 1) out.leaves += leaf_last - leaf_first, leaf_first = hit.range;
      leaf_last = hit.range, near = hit.range + 0.15;
    }
    if (leaf_hits > out.walls) out.leaves += std::max(leaf_last - leaf_first, 0.3);
    if (out.leaves > 0 && out.walls == 0) out.loss += 0.2 * std::pow(299.792458 / wavelength, 0.3) * std::pow(std::min(out.leaves, 400.0), 0.6);
    if (!out.walls) return out;
    const double through = earth ? 200 : out.walls * wall_loss;
    // Around it: over the top and past both sides, bent at one edge.
    double around = 200;
    const double middle = 0.5 * (first + last), after = std::max(far - middle, 0.1), before_it = std::max(middle, 0.1);
    const radio::Vec3 at = a + d * (middle / far);
    const double flat = std::hypot(d.x, d.y);
    const radio::Vec3 side = flat > 1e-6 ? radio::Vec3{-d.y / flat, d.x / flat, 0} : radio::Vec3{1, 0, 0};
    for (const radio::Vec3 &out_of : {radio::Vec3{0, 0, 1}, side, side * -1.0}) {
      double low = 0, high = 1;
      const auto clear = [&](double h) { return Clear(a, at + out_of * h) && Clear(at + out_of * h, b); };
      while (high < 400 && !clear(high)) low = high, high *= 2;
      if (high >= 400) continue;
      for (int i = 0; i < 7; ++i) {
        const double h = 0.5 * (low + high);
        (clear(h) ? high : low) = h;
      }
      around = std::min(around, KnifeEdge(high, before_it, after, wavelength));
    }
    out.loss += std::min(through, around);
    return out;
  }
  double Level(const radio::Vec3 &p) {
    auto &[height, since] = levels[{static_cast<int>(std::floor(p.x)), static_cast<int>(std::floor(p.y)), static_cast<int>(std::floor(p.z))}];
    if (since > 0 && now + 1 >= since && now + 1 - since < 5) return height;
    if (levels.size() > 20000) {
      levels.clear();
      return Level(p);
    }
    const double from[3] = {p.x, p.y, p.z}, down[3] = {0, 0, -1};
    const Hit hit = look(from, down, 0, 3000, false, carriers);
    since = now + 1;
    return height = std::isfinite(hit.range) ? p.z - hit.range : 0;
  }

  // ---- settings
  static void Set(One &r, const std::vector<Word> &words) {
    for (const Word &w : words)
      if (w.key == "profile") {
        const double gain = r.antenna.peak_dbi;
        try {
          r.profile = radio::find_profile(w.text);
        } catch (const std::invalid_argument &e) {
          throw std::runtime_error(e.what());
        }
        r.type = w.text, r.antenna.peak_dbi = gain;
      }
    for (const Word &w : words) {
      const auto knob = std::find_if(std::begin(kKnobs), std::end(kKnobs), [&](const Knob &k) { return w.key == k.key; });
      const auto count = std::find_if(std::begin(kCounts), std::end(kCounts), [&](const Count &k) { return w.key == k.key; });
      if (knob != std::end(kKnobs)) r.profile.*knob->value = w.Number(knob->least, knob->most);
      else if (count != std::end(kCounts)) r.profile.*count->value = static_cast<int>(std::lround(w.Number(count->least, count->most)));
      else if (w.key == "profile" || w.key == "model" || w.key == "radio") continue;
      else if (w.key == "name") {
        if (w.text.empty() || w.text.find_first_of(" /\"") != std::string::npos) throw std::runtime_error("the name of a radio has no spaces and no /");
        r.name = w.text;
      } else if (w.key == "net") r.net = w.text;
      else if (w.key == "link") r.link = w.text;
      else if (w.key == "address") r.address = w.text;
      else if (w.key == "peer") r.peer = w.text;
      else if (w.key == "listen") r.listen = w.text;
      else if (w.key == "to") r.to = w.text;
      else if (w.key == "reach") r.reach = w.Number(0, 1e5);
      else if (w.key == "reach_first") r.reach_first = w.Yes();
      else if (w.key == "on") r.on = w.Yes();
      else if (w.key == "airframe") r.airframe = w.Yes();
      else if (w.key == "gain") r.antenna.peak_dbi = w.Number(-30, 60);
      else if (w.key == "null") r.antenna.null_db = w.Number(-80, 0);
      else if (w.key == "antenna") {
        if (w.text != "dipole" && w.text != "all") throw std::runtime_error("antenna is dipole or all (the same in every direction)");
        r.antenna.dipole = w.text == "dipole";
      } else if (w.key == "at") {
        const auto v = Three(w);
        r.antenna.position = {v[0], v[1], v[2]};
      } else if (w.key == "place") {
        const auto v = Three(w);
        r.pose.position = {v[0], v[1], v[2]};
      } else if (w.key == "axis") {
        const auto v = Three(w);
        const radio::Vec3 a{v[0], v[1], v[2]};
        if (a.norm() < 1e-6) throw std::runtime_error("axis has no direction");
        r.antenna.axis = a * (1 / a.norm());
      } else if (w.key == "access") {
        if (w.text != "csma" && w.text != "tdma") throw std::runtime_error("access is csma (listen first) or tdma (take turns)");
        r.profile.access = w.text == "csma" ? radio::Access::Csma : radio::Access::Tdma;
      } else {
        throw std::runtime_error("radio: there is no " + w.key);
      }
    }
    if (!r.listen.empty()) Port::Address(r.listen, "listen");
    if (!r.to.empty()) Port::Address(r.to, "to");
  }
  static std::string Settings(const One &r) {
    std::ostringstream out;
    if (r.of.empty()) out << "name=" << r.name << " place=" << Written(r.pose.position) << ' ';
    out << "on=" << (r.on ? "yes" : "no") << " net=" << Quoted(r.net) << " profile=" << r.type;
    for (const Knob &k : kKnobs) out << ' ' << k.key << '=' << Short(r.profile.*k.value);
    for (const Count &k : kCounts) out << ' ' << k.key << '=' << r.profile.*k.value;
    out << " access=" << (r.profile.access == radio::Access::Csma ? "csma" : "tdma") << " antenna=" << (r.antenna.dipole ? "dipole" : "all") << " gain=" << Short(r.antenna.peak_dbi)
        << " null=" << Short(r.antenna.null_db) << " at=" << Written(r.antenna.position) << " axis=" << Written(r.antenna.axis) << " airframe=" << (r.airframe ? "yes" : "no")
        << " reach=" << Short(r.reach) << " reach_first=" << (r.reach_first ? "yes" : "no");
    for (const auto &[key, text] : {std::pair<const char *, const std::string &>{"link", r.link}, {"address", r.address}, {"peer", r.peer}, {"listen", r.listen}, {"to", r.to}}) out << ' ' << key << '=' << Quoted(text);
    return out.str();
  }
  std::string AirWords() const {
    std::ostringstream out;
    for (const AirKnob &k : kAir) out << k.key << '=' << Short(air.*k.value) << ' ';
    out << "ground=" << (air.ground ? "yes" : "no") << " walls=" << (walls ? "yes" : "no") << " wall_loss=" << Short(wall_loss);
    return out.str();
  }
  void SetAir(const std::vector<Word> &words) {
    radio::Environment next = air;
    bool w_ = walls;
    double loss = wall_loss;
    for (const Word &w : words) {
      const auto knob = std::find_if(std::begin(kAir), std::end(kAir), [&](const AirKnob &k) { return w.key == k.key; });
      if (knob != std::end(kAir)) next.*knob->value = w.Number(knob->least, knob->most);
      else if (w.key == "ground") next.ground = w.Yes();
      else if (w.key == "walls") w_ = w.Yes();
      else if (w.key == "wall_loss") loss = w.Number(0, 200);
      else throw std::runtime_error("radio air: there is no " + w.key);
    }
    air = next, walls = w_, wall_loss = loss, dirty = true, air_set = true;
    seen.clear();
  }
  static void Set(Jammer &j, const std::vector<Word> &words) {
    for (const Word &w : words) {
      if (w.key == "jammer" || w.key == "name") j.name = w.text;
      else if (w.key == "model") j.of = w.text;
      else if (w.key == "at") {
        const auto v = Three(w);
        j.at = {v[0], v[1], v[2]};
      } else if (w.key == "power") j.power = w.Number(-60, 100);
      else if (w.key == "frequency") j.frequency = w.Number(0, 100000);
      else if (w.key == "bandwidth") j.bandwidth = w.Number(0.001, 10000);
      else if (w.key == "on") j.on = w.Yes();
      else throw std::runtime_error("jammer: there is no " + w.key);
    }
    if (j.name.empty()) throw std::runtime_error("a jammer needs a name");
  }
  static std::string Settings(const Jammer &j) {
    std::ostringstream out;
    out << "name=" << Quoted(j.name) << " on=" << (j.on ? "yes" : "no") << " at=" << Written(j.at) << " power=" << Short(j.power) << " frequency=" << Short(j.frequency) << " bandwidth=" << Short(j.bandwidth);
    if (!j.of.empty()) out << " model=" << Quoted(j.of);
    return out.str();
  }
  static std::vector<Word> Attributes(const sdf::ElementPtr &e) {
    std::vector<Word> out;
    for (size_t i = 0; i < e->GetAttributeCount(); ++i) out.push_back({e->GetAttribute(static_cast<unsigned>(i))->GetKey(), e->GetAttribute(static_cast<unsigned>(i))->GetAsString()});
    return out;
  }

  // Opens its port and its topics. Throws when the port is taken.
  void Begin(One &r) {
    r.port->Open(r.listen, r.to);
    const std::string base = (r.of.empty() ? "/radio/" : "/model/" + r.of + "/radio/") + r.name;
    const auto topic = [&](const char *end) { return gz::transport::TopicUtils::AsValidTopic(base + end); };
    r.out = node.Advertise<gz::msgs::Dataframe>(topic("/received"));
    r.state = node.Advertise<gz::msgs::Param_V>(topic("/state"));
    r.ears = std::make_shared<gz::transport::Node>();
    const std::string full = r.Full();
    std::function<void(const gz::msgs::Dataframe &)> hear = [this, full](const gz::msgs::Dataframe &m) {
      std::lock_guard lock(asked_mutex);
      if (asked.size() < 100000) asked.emplace_back(full, m);
    };
    r.ears->Subscribe(topic("/send"), hear);
    dirty = true;
  }
  int Find(const std::string &full) const {
    for (size_t i = 0; i < all.size(); ++i)
      if (all[i].Full() == full) return static_cast<int>(i);
    return -1;
  }
  int Meaning(const std::string &name) const {
    std::vector<std::string> names;
    for (const One &r : all) names.push_back(r.Full());
    const int i = Meant(names, name);
    if (i >= 0) return i;
    std::string known;
    for (const auto &n : names) known += (known.empty() ? "" : " ") + n;
    throw std::runtime_error("there is no radio " + name + (known.empty() ? "; this world has none" : "; there are: " + known));
  }

  // Who talks with whom, made anew after every change. What is in the air then is lost.
  void Group() {
    for (auto &[name, net] : nets)
      if (net.ether) {
        const auto &s = net.ether->statistics();
        before.weak += s.weak, before.collided += s.collided, before.busy += s.busy, before.dropped += s.dropped, before.relayed += s.relayed, before.airtime += s.airtime;
      }
    nets.clear(), packets.clear(), falling.clear(), dirty = false;
    for (auto &r : all) r.stream_net = nullptr;
    for (size_t i = 0; i < all.size(); ++i) nets[all[i].Channel()].members.push_back(i);
    for (auto &[name, net] : nets) {
      const radio::Profile &first = all[net.members[0]].profile;
      const double wavelength = 299.792458 / first.frequency_mhz;
      net.frequency = first.frequency_mhz, net.bandwidth = first.bandwidth_mhz;
      radio::Environment e = air;
      e.moving_interferers = &net.jammers;
      if (walls) {
        e.obstruction_db = [this, wavelength](const radio::Vec3 &a, const radio::Vec3 &b) { return Between(a, b, wavelength).loss; };
        e.ground_level = [this](const radio::Vec3 &a, const radio::Vec3 &b) { return 0.5 * (Level(a) + Level(b)); };
      }
      net.ether = std::make_unique<radio::Ether>(first, e, std::hash<std::string>{}(name) ^ 0x5eedull);
      for (size_t i : net.members) net.ether->add_station(all[i].antenna, all[i].pose, &all[i].profile);
      for (size_t k = 0; k < net.members.size(); ++k) net.ether->enable(static_cast<int>(k), all[net.members[k]].on, all[net.members[k]].on);
      for (size_t k = 0; k < net.members.size(); ++k) Tune(net, k, all[net.members[k]].reach);
      net.ether->advance(now);
      Jam(net);
    }
  }
  void Jam(Net &net) {
    net.jammers.clear();
    for (const auto &j : jammers) {
      if (!j.on || !j.now) continue;
      double share = 1;  // of its power that falls into the channel
      if (j.frequency > 0) {
        const double low = std::max(j.frequency - j.bandwidth / 2, net.frequency - net.bandwidth / 2), high = std::min(j.frequency + j.bandwidth / 2, net.frequency + net.bandwidth / 2);
        share = std::max(high - low, 0.0) / j.bandwidth;
      }
      if (share > 0) net.jammers.push_back({*j.now, j.power + radio::to_db(share)});
    }
  }
  // A module that can choose takes the rate and the power that are enough for so many metres.
  void Tune(Net &net, size_t k, double reach) {
    const One &r = all[net.members[k]];
    if (!r.profile.rates.empty()) net.ether->tune(static_cast<int>(k), reach > 0 ? radio::quietest(r.profile, r.antenna, reach, air.extra_loss_db) : r.profile);
  }
  void Say(size_t i, std::string data, std::string to, double when, bool from_port = false) {
    One &r = all[i];
    double reach = r.reach;
    bool confirmed = false;
    if (from_port && r.reach_first) {
      if (data.size() < 2) return;
      const int word = static_cast<uint8_t>(data[0]) | static_cast<uint8_t>(data[1]) << 8;
      reach = word & 0x7fff, confirmed = word & 0x8000;
      data.erase(0, 2);
      if (confirmed) {
        if (data.empty() || !data[0] || data.size() < 1u + static_cast<uint8_t>(data[0])) return;
        to = data.substr(1, static_cast<uint8_t>(data[0]));
        data.erase(0, 1 + to.size());
      }
    }
    if (!r.on) return;
    for (auto &[name, net] : nets)
      for (size_t k = 0; k < net.members.size(); ++k)
        if (net.members[k] == i) {
          size_t one = net.members.size();
          if (confirmed)
            while (one-- > 0 && (one == k || !For(all[net.members[one]], to))) {}
          if (confirmed && one >= net.members.size()) return;  // nobody has this address
          if (!confirmed && std::abs(reach - r.reach) > 0.04 * r.reach) r.reach = reach, Tune(net, k, reach);
          packets[++number] = {data, to, r.Address(), when, 0};
          if (confirmed) Stream(net, k, one, reach, static_cast<int>(data.size()), when);
          else net.ether->send(static_cast<int>(k), number, static_cast<int>(data.size()), when);
          ++r.sent;
          return;
        }
  }
  // A packet for one receiver that confirms it, see docs/radio.md.
  void Stream(Net &net, size_t k, size_t to, double reach, int bytes, double when) {
    One &r = all[net.members[k]];
    if (net.ether.get() != r.stream_net || std::abs(reach - r.stream_reach) > 0.04 * r.stream_reach) {
      r.stream_reach = reach, r.stream_net = net.ether.get();
      constexpr double kMargin = 20;  // dB, enough for fading on most tries
      net.ether->tune_stream(static_cast<int>(k), reach > 0 ? radio::from_fastest(r.profile, r.antenna, reach, air.extra_loss_db, kMargin) : std::vector{r.profile});
    }
    net.ether->send_stream(static_cast<int>(k), static_cast<int>(to), number, bytes, when);
  }
  static bool For(const One &r, const std::string &to) { return to.empty() || to == "broadcast" || to == "multicast" || to == r.Address() || to == r.Full(); }

  struct Quality {
    radio::Budget budget;
    double noise = 0, margin = 0, loss = 0;  // dBm, dB above what is needed, share of packets of 100 bytes
    Blocked blocked;
  };
  Quality Judge(Net &net, int from, int to, int bytes = 100) {
    Quality q;
    q.budget = net.ether->budget(from, to);
    const radio::Link &link = net.ether->link(from);
    const double noise = net.ether->noise_mw(from, to);
    q.noise = radio::to_db(noise);
    q.margin = q.budget.power_dbm - q.noise - (link.profile().sensitivity_dbm - link.thermal_noise_dbm());
    // Over the slow changes that shadows bring.
    for (double z : {-1.28, -0.52, 0.0, 0.52, 1.28}) q.loss += 0.2 * link.packet_loss(q.budget.power_dbm + z * air.shadow_db, noise, 0, bytes);
    if (walls) {
      const One &a = all[net.members[static_cast<size_t>(from)]], &b = all[net.members[static_cast<size_t>(to)]];
      q.blocked = Between(a.pose.position + a.pose.attitude.rotate(a.antenna.position), b.pose.position + b.pose.attitude.rotate(b.antenna.position), 299.792458 / net.frequency);
    }
    return q;
  }
};

Radios::Radios(Look look) : impl_(std::make_unique<Impl>(std::move(look))) {}
Radios::~Radios() = default;

void Radios::ReadScene(const gz::sim::EntityComponentManager &ecm) {
  using namespace gz::sim;
  Impl &m = *impl_;
  std::lock_guard lock(m.mutex);
  const Entity world = worldEntity(ecm);
  if (!m.world_read && world != kNullEntity) {
    const auto *sdf = ecm.Component<components::WorldSdf>(world);
    if (const auto e = sdf ? sdf->Data().Element() : nullptr) {
      m.world_read = true;
      const auto each = [&](const char *kind, const auto &take) {
        if (!e->HasElement(kind)) return;
        for (auto child = e->FindElement(kind); child; child = child->GetNextElement(kind)) try {
            take(Impl::Attributes(child));
          } catch (const std::exception &error) {
            std::fprintf(stderr, "[robosim] <%s>: %s\n", kind, error.what());
          }
      };
      each("robosim:radio_air", [&](const std::vector<Word> &words) { m.SetAir(words); });
      each("robosim:jammer", [&](const std::vector<Word> &words) {
        Impl::Jammer j;
        Impl::Set(j, words);
        m.jammers.push_back(j);
      });
      each("robosim:radio", [&](const std::vector<Word> &words) {
        Impl::One r;
        r.airframe = false, r.antenna.position = {0, 0, 0};
        Impl::Set(r, words);
        m.Begin(r);
        m.all.push_back(std::move(r));
      });
    }
  }
  m.models.clear();
  const size_t many = m.all.size();
  m.all.erase(std::remove_if(m.all.begin(), m.all.end(), [&](const Impl::One &r) { return r.model != kNullEntity && !ecm.HasEntity(r.model); }), m.all.end());
  m.dirty |= m.all.size() != many;
  ecm.Each<components::Model, components::Name, components::ModelSdf>([&](const Entity &id, const auto *, const auto *name, const auto *sdf) {
    const Entity top = topLevelModel(id, ecm);
    if (top == id) m.models[name->Data()] = id;
    const auto e = sdf->Data().Element();
    if (!e || !e->HasElement("robosim:radio")) return true;
    const auto *own = ecm.Component<components::Name>(top);
    for (auto child = e->FindElement("robosim:radio"); child; child = child->GetNextElement("robosim:radio")) try {
        Impl::One r;
        r.model = r.body = top, r.of = own ? own->Data() : name->Data();
        Impl::Set(r, Impl::Attributes(child));
        if (m.Find(r.Full()) >= 0) continue;
        if (!r.link.empty())
          if (const Entity link = Model(id).LinkByName(ecm, r.link); link != kNullEntity) r.body = link;
        try {
          m.Begin(r);
        } catch (const std::exception &error) {  // it works without the port
          std::fprintf(stderr, "[robosim] %s: %s\n", r.Full().c_str(), error.what());
        }
        m.all.push_back(std::move(r));
      } catch (const std::exception &error) {
        std::fprintf(stderr, "[robosim] <robosim:radio> of %s: %s\n", name->Data().c_str(), error.what());
      }
    return true;
  });
  m.carriers.clear();
  for (const auto &r : m.all)
    if (r.model != kNullEntity) m.carriers.insert(r.model);
  m.seen.clear(), m.levels.clear();
}

void Radios::PostUpdate(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm) {
  using namespace gz::sim;
  Impl &m = *impl_;
  std::lock_guard lock(m.mutex);
  if (m.all.empty()) return;
  const double now = std::chrono::duration<double>(info.simTime).count();
  if (now < m.now) m.dirty = true, m.seen.clear(), m.levels.clear(), m.next_state = 0, m.began = now;
  m.now = now;
  for (auto &r : m.all) {
    if (r.body == kNullEntity) continue;
    const auto pose = worldPose(r.body, ecm);
    r.pose = {{pose.Pos().X(), pose.Pos().Y(), pose.Pos().Z()}, {pose.Rot().W(), pose.Rot().X(), pose.Rot().Y(), pose.Rot().Z()}, r.airframe};
  }
  for (auto &r : m.all) r.pose.airframe = r.airframe;
  for (auto &j : m.jammers) {
    j.now = j.at;
    if (j.of.empty()) continue;
    const auto carrier = m.models.find(j.of);
    j.now.reset();
    if (carrier == m.models.end()) continue;
    const auto place = worldPose(carrier->second, ecm).CoordPositionAdd(gz::math::Vector3d(j.at.x, j.at.y, j.at.z));
    j.now = radio::Vec3{place.X(), place.Y(), place.Z()};
  }
  if (m.dirty) m.Group();
  for (auto &[name, net] : m.nets) {
    for (size_t k = 0; k < net.members.size(); ++k) net.ether->move(static_cast<int>(k), m.all[net.members[k]].pose);
    m.Jam(net);
  }
  if (info.paused) return;
  std::vector<std::pair<std::string, gz::msgs::Dataframe>> asked;
  {
    std::lock_guard l(m.asked_mutex);
    asked.swap(m.asked);
  }
  for (auto &[full, message] : asked)
    if (const int i = m.Find(full); i >= 0) m.Say(static_cast<size_t>(i), message.data(), message.dst_address(), now);
  for (size_t i = 0; i < m.all.size(); ++i)
    for (std::string data; m.all[i].port->Read(data);) m.Say(i, data, m.all[i].peer, now, true);
  for (auto &[name, net] : m.nets)
    for (const auto &d : net.ether->advance(now)) m.falling.emplace(d.time, Impl::Falling{net.members[static_cast<size_t>(d.to)], d.packet, d.power_dbm, d.hops});
  while (!m.falling.empty() && m.falling.begin()->first <= now) {
    const Impl::Falling f = m.falling.begin()->second;
    m.falling.erase(m.falling.begin());
    const auto packet = m.packets.find(f.packet);
    Impl::One &r = m.all[f.one];
    if (packet == m.packets.end() || !Impl::For(r, packet->second.to)) continue;
    ++r.received, r.last_power = f.power;
    r.port->Write(packet->second.data);
    if (!r.out.HasConnections()) continue;
    gz::msgs::Dataframe out;
    SetTime(out.mutable_header(), std::llround(now * 1e9));
    const auto note = [&](const char *key, double value) {
      auto *entry = out.mutable_header()->add_data();
      entry->set_key(key), entry->add_value(Short(value));
    };
    note("rssi", std::round(f.power * 10) / 10), note("delay", now - packet->second.since), note("hops", f.hops);
    out.set_src_address(packet->second.from), out.set_dst_address(packet->second.to), out.set_data(packet->second.data);
    r.out.Publish(out);
  }
  if (m.packets.size() > 4000 || (m.number % 512 == 0 && !m.packets.empty()))
    for (auto it = m.packets.begin(); it != m.packets.end();) it = now - it->second.since > 10 ? m.packets.erase(it) : std::next(it);
  if (now < m.next_state) return;
  m.next_state = now + 0.5;
  for (auto &[name, net] : m.nets)
    for (size_t k = 0; k < net.members.size(); ++k) {
      Impl::One &r = m.all[net.members[k]];
      if (!r.state.HasConnections()) continue;
      gz::msgs::Param_V out;
      SetTime(out.mutable_header(), std::llround(now * 1e9));
      const auto put = [](gz::msgs::Param *p, const char *key, double value) {
        gz::msgs::Any any;
        any.set_type(gz::msgs::Any::DOUBLE), any.set_double_value(value);
        (*p->mutable_params())[key] = any;
      };
      for (size_t j = 0; j < net.members.size(); ++j) {
        if (j == k) continue;
        const auto q = m.Judge(net, static_cast<int>(j), static_cast<int>(k));
        auto *p = out.add_param();
        gz::msgs::Any from;
        from.set_type(gz::msgs::Any::STRING), from.set_string_value(m.all[net.members[j]].Full());
        (*p->mutable_params())["from"] = from;
        put(p, "distance", q.budget.distance), put(p, "rssi", q.budget.power_dbm), put(p, "margin", q.margin), put(p, "loss", q.loss), put(p, "blocked", q.blocked.loss);
      }
      r.state.Publish(out);
    }
}

std::string Radios::Tell(const std::string &words) {
  Impl &m = *impl_;
  std::lock_guard lock(m.mutex);
  auto all = Words(words);
  const auto take = [&](const char *key) -> std::optional<std::string> {
    for (auto it = all.begin(); it != all.end(); ++it)
      if (it->key == key) {
        const std::string text = it->text;
        all.erase(it);
        return text;
      }
    return std::nullopt;
  };
  if (all.empty()) {
    std::string radios, jammers, profiles;
    for (const auto &r : m.all) radios += (radios.empty() ? "" : " ") + r.Full();
    for (const auto &j : m.jammers) jammers += (jammers.empty() ? "" : " ") + j.name;
    for (const auto &p : radio::profiles()) profiles += (profiles.empty() ? "" : " ") + p.name;
    return "radios=\"" + radios + "\" jammers=\"" + jammers + "\" profiles=\"" + profiles + '"';
  }
  if (all[0].key == "air") {
    all.erase(all.begin());
    if (!all.empty()) m.SetAir(all), m.changed = true;
    return m.AirWords();
  }
  if (const auto name = take("jammer")) {
    auto at = std::find_if(m.jammers.begin(), m.jammers.end(), [&](const auto &j) { return j.name == *name; });
    if (take("remove")) {
      if (at == m.jammers.end()) throw std::runtime_error("there is no jammer " + *name);
      m.jammers.erase(at), m.changed = true;
      return "removed=" + Quoted(*name);
    }
    if (at == m.jammers.end() && all.empty()) throw std::runtime_error("there is no jammer " + *name + "; make one with at=0,0,2 power=30");
    Impl::Jammer next = at == m.jammers.end() ? Impl::Jammer{} : *at;
    next.name = *name;
    Impl::Set(next, all);
    if (!next.of.empty() && !m.models.count(next.of)) throw std::runtime_error("there is no model " + next.of);
    if (!all.empty()) {
      m.changed = true;
      if (next.of.empty()) next.now = next.at;
      if (at == m.jammers.end()) m.jammers.push_back(next);
      else *at = next;
    }
    for (auto &[channel, net] : m.nets) m.Jam(net);
    return Impl::Settings(next);
  }
  const bool links = all[0].key == "links" && all[0].text.empty();
  const bool pair = std::any_of(all.begin(), all.end(), [](const Word &w) { return w.key == "from"; });
  if ((links || pair) && m.dirty) m.Group();
  if (links) {
    std::ostringstream out;
    out << "time=" << Short(m.now);
    for (auto &[name, net] : m.nets)
      for (size_t a = 0; a < net.members.size(); ++a)
        for (size_t b = 0; b < net.members.size(); ++b) {
          if (a == b || !m.all[net.members[a]].on || !m.all[net.members[b]].on) continue;
          const auto q = m.Judge(net, static_cast<int>(a), static_cast<int>(b));
          out << " link=\"" << m.all[net.members[a]].Full() << ' ' << m.all[net.members[b]].Full() << ' ' << std::round(q.budget.distance * 10) / 10 << ' ' << std::round(q.budget.power_dbm * 10) / 10 << ' '
              << std::round(q.margin * 10) / 10 << ' ' << std::round(q.loss * 1000) / 1000 << ' ' << std::round(q.blocked.loss * 10) / 10 << ' ' << q.blocked.walls << '"';
        }
    return out.str();
  }
  if (pair) {
    const std::string from = *take("from"), to = take("to").value_or("");
    int bytes = 100;
    for (const Word &w : all) {
      if (w.key != "bytes") throw std::runtime_error("radio: from=, to= and bytes= belong together, not " + w.key);
      bytes = static_cast<int>(w.Number(1, 65000));
    }
    const size_t a = static_cast<size_t>(m.Meaning(from)), b = static_cast<size_t>(m.Meaning(to));
    if (a == b) throw std::runtime_error("from and to are the same radio");
    for (auto &[name, net] : m.nets) {
      const auto i = std::find(net.members.begin(), net.members.end(), a), j = std::find(net.members.begin(), net.members.end(), b);
      if (i == net.members.end() || j == net.members.end()) continue;
      const auto q = m.Judge(net, static_cast<int>(i - net.members.begin()), static_cast<int>(j - net.members.begin()), bytes);
      const auto &l = q.budget;
      std::ostringstream out;
      out.precision(5);
      out << "from=" << Quoted(m.all[a].Full()) << " to=" << Quoted(m.all[b].Full()) << " distance=" << l.distance << " power=" << l.power_dbm << " noise=" << q.noise << " margin=" << q.margin << " loss=" << q.loss
          << " free_space=" << l.free_space_db << " gain_from=" << l.tx_gain_dbi << " gain_to=" << l.rx_gain_dbi << " bodies=" << l.body_db << " polarisation=" << l.polarisation_db << " ground=" << l.ground_db
          << " blocked=" << q.blocked.loss << " walls=" << q.blocked.walls << " leaves=" << q.blocked.leaves << " airtime_ms=" << net.ether->link(static_cast<int>(i - net.members.begin())).profile().airtime(bytes) * 1e3;
      return out.str();
    }
    return "from=" + Quoted(m.all[a].Full()) + " to=" + Quoted(m.all[b].Full()) + " loss=1 reason=\"other nets or frequencies\"";
  }
  const auto name = take("radio"), model = take("model");
  const bool remove = take("remove").has_value();
  int i = -1;
  if (name && m.Find(model ? *model + "/" + *name : *name) >= 0) i = m.Find(model ? *model + "/" + *name : *name);
  else if (name && !model && !std::any_of(all.begin(), all.end(), [](const Word &w) { return w.key == "place"; })) i = m.Meaning(*name);
  else if (model && !name) {
    for (size_t k = 0; k < m.all.size() && i < 0; ++k)
      if (m.all[k].of == *model) i = static_cast<int>(k);
    if (i < 0 && all.empty()) throw std::runtime_error(*model + " has no radio; give it one with profile=esp32c5_6m");
  }
  if (!name && !model) throw std::runtime_error("radio: say which, with radio=NAME or model=NAME; or links, air, jammer=NAME");
  if (remove) {
    if (i < 0) throw std::runtime_error("there is no such radio");
    const std::string full = m.all[static_cast<size_t>(i)].Full();
    m.changed |= m.all[static_cast<size_t>(i)].of.empty(), m.dirty = true;
    m.all.erase(m.all.begin() + i);
    return "removed=" + Quoted(full);
  }
  Impl::One next;
  if (i >= 0) next = m.all[static_cast<size_t>(i)];
  else if (model) {
    const auto at = m.models.find(*model);
    if (at == m.models.end()) throw std::runtime_error("there is no model " + *model);
    next.model = next.body = at->second, next.of = *model;
  } else {
    next.airframe = false, next.antenna.position = {0, 0, 0};
  }
  if (name && i < 0) all.insert(all.begin(), Word{"name", *name});
  if (!all.empty()) {
    const std::string ports = next.listen + "|" + next.to, full = i >= 0 ? next.Full() : "";
    Impl::Set(next, all);
    if (i >= 0 && next.Full() != full) throw std::runtime_error("the name of a radio stays as it is");
    if (i < 0) {
      if (m.Find(next.Full()) >= 0) throw std::runtime_error(next.Full() + " is there already");
      m.Begin(next);
      m.all.push_back(next), i = static_cast<int>(m.all.size()) - 1;
      if (next.model != kNullEntity) m.carriers.insert(next.model);
    } else {
      if (ports != next.listen + "|" + next.to) next.port->Open(next.listen, next.to);
      m.all[static_cast<size_t>(i)] = next;
    }
    m.changed |= next.of.empty(), m.dirty = true;
    m.seen.clear();
  }
  const Impl::One &r = m.all[static_cast<size_t>(i)];
  std::ostringstream out;
  out << "radio=" << Quoted(r.Full()) << ' ' << Impl::Settings(r) << " sent=" << r.sent << " received=" << r.received;
  Impl::Totals t = m.before;
  for (const auto &[channel, net] : m.nets)
    if (net.ether && channel == r.Channel()) {
      const auto &s = net.ether->statistics();
      t.weak += s.weak, t.collided += s.collided, t.busy += s.busy, t.dropped += s.dropped, t.relayed += s.relayed, t.airtime += s.airtime;
    }
  out << " net_weak=" << t.weak << " net_collided=" << t.collided << " net_dropped=" << t.dropped << " channel_used=" << std::round(1000 * t.airtime / std::max(m.now - m.began, 0.1)) / 1000;
  return out.str();
}

bool Radios::Changed(std::vector<std::string> &radios, std::vector<std::string> &air, std::vector<std::string> &jammers) {
  Impl &m = *impl_;
  std::lock_guard lock(m.mutex);
  if (!m.changed) return false;
  m.changed = false;
  for (const auto &r : m.all)
    if (r.of.empty()) radios.push_back(Impl::Settings(r));
  if (m.air_set) air.push_back(m.AirWords());
  for (const auto &j : m.jammers) jammers.push_back(Impl::Settings(j));
  return true;
}

}  // namespace robosim

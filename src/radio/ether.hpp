// The shared channel: who transmits when, who hears it, who talks over whom. Event based, independent of the
// simulator's step. The caller moves the stations, hands over packets and collects what arrived.
#pragma once
#include <cstdint>
#include <functional>
#include <map>
#include <queue>
#include <random>
#include <set>
#include <vector>

#include "link.hpp"

namespace radio {

struct Delivery {
  int from, to;       // stations; `from` wrote the packet, somebody else may have passed it on
  uint64_t packet;    // the caller's number
  double time;        // s, when the receiving computer has it
  double power_dbm;
  int hops;
};

struct Statistics {  // counted per receiver
  uint64_t sent{0}, relayed{0};
  uint64_t received{0}, weak{0}, collided{0}, busy{0};  // busy: the receiver was transmitting itself
  uint64_t dropped{0};                                 // the module's queue was full
  double airtime{0};                                   // s, all stations together
  std::vector<double> station_airtime;
};

class Ether {
 public:
  Ether(Profile profile, Environment environment, uint64_t seed = 1);

  // `sender`: this station sends with other settings than the rest, for example slower and more robust.
  int add_station(const Antenna& antenna, const Pose& pose, const Profile* sender = nullptr);
  void move(int station, const Pose& pose) { stations_[station].pose = pose; }
  void enable(int station, bool sends, bool hears) { stations_[station].sends = sends, stations_[station].hears = hears; }
  // `time` may lie ahead, but not before the last advance(). Do not round it to simulation steps: packets that
  // start at the same instant collide.
  void send(int station, uint64_t packet, int bytes, double time) { arrivals_.push({time + host_delay(), station, {packet, station, bytes, 0}}); }
  std::vector<Delivery> advance(double time);  // everything up to this time, in no particular order

  Budget budget(int from, int to) const;
  const Link& link(int station) const { return stations_[station].link; }  // for what it sends
  double noise_mw(int from, int to) const { return stations_[from].link.noise_mw(stations_[to].pose, stations_[to].antenna); }
  const Statistics& statistics() const { return statistics_; }
  const Profile& profile() const { return profile_; }

 private:
  int relay_every() const { return profile_.relay_every > 0 ? profile_.relay_every : 1 + (static_cast<int>(stations_.size()) - 2) / 25; }  // without the ground station

  struct Packet {
    uint64_t number;
    int origin, bytes, hops;
    bool relay{true};  // one of those that others may pass on
  };
  struct Waiting {
    Packet packet;
    double since;
    int copies;  // heard from others while waiting
  };
  struct Station {
    explicit Station(const Link& sender) : link(sender) {}
    Link link;  // for what it sends
    Antenna antenna;
    Pose pose;
    bool sends{true}, hears{true}, transmitting{false};
    std::vector<Packet> queue;
    unsigned written{0};
    std::vector<Waiting> relays;          // to be passed on after a short wait
    double access{kNever};                // when it will transmit if nobody disturbs
    double quiet_since{-1};
    int busy{0}, slots{0};                // transmissions it hears now; back-off slots left
    std::map<int, double> heard;              // when it last heard each station directly
    std::set<std::pair<int, uint64_t>> seen;  // to recognise copies
  };
  struct Arrival {  // the companion computer hands a packet to the module
    double time;
    int station;
    Packet packet;
    bool operator>(const Arrival& o) const { return time > o.time; }
  };
  struct Transmission {
    int station;
    Packet packet;
    double start, end;
    std::vector<double> power, own;  // per station: mW received, and the sum of everything that overlapped
    std::vector<bool> deaf, sensed;
  };
  struct Channel {  // between two stations, the same in both directions
    double re{0}, im{0}, shadow{0};
    Vec3 between;
    bool fresh{true};
  };
  static constexpr double kNever = 1e300;

  double host_delay() { return 1e-3 * std::max(0.0, profile_.host_delay_ms + profile_.host_jitter_ms * normal_(rng_)); }
  bool relay_helps(int station, int writer, double now) const;
  double received(int from, int to);
  void accept(const Arrival& a);
  void plan(int station, double now);
  void start(int station, double now);
  void finish(size_t index, std::vector<Delivery>& out);

  Profile profile_;
  Environment env_;
  Link link_;
  std::mt19937_64 rng_;
  std::normal_distribution<double> normal_{0, 1};
  std::uniform_real_distribution<double> uniform_{0, 1};
  std::vector<Station> stations_;
  std::priority_queue<Arrival, std::vector<Arrival>, std::greater<>> arrivals_;
  std::vector<Transmission> active_;
  std::map<std::pair<int, int>, Channel> channels_;
  Statistics statistics_;
};

}  // namespace radio

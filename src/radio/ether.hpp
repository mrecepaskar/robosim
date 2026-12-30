// The shared channel: who transmits when, who hears it, who talks over whom. Event based, independent of the
// simulator's step. The caller moves the stations, hands over packets and collects what arrived.
#pragma once
#include <cstdint>
#include <functional>
#include <map>
#include <queue>
#include <random>
#include <set>
#include <unordered_map>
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
  void move(int station, const Pose& pose) { stations_[station].pose = pose, moved_ = true; }
  void enable(int station, bool sends, bool hears) { stations_[station].sends = sends, stations_[station].hears = hears; }
  // `time` may lie ahead, but not before the last advance(). Do not round it to simulation steps: packets that
  // start at the same instant collide.
  void send(int station, uint64_t packet, int bytes, double time) { arrivals_.push({time + host_delay(), station, {packet, station, bytes, 0}}); }
  // For one receiver that confirms every packet, as Wi-Fi does; without that the module sends it again, kTries times in all.
  // Meant for a stream such as video beside short packets that everybody needs: with settings of its own (tune_stream), only
  // when nothing else waits, and with room for more packets. That confirmations get lost is left out.
  void send_stream(int station, int to, uint64_t packet, int bytes, double time) { arrivals_.push({time + host_delay(), station, {packet, station, bytes, 0, false, true, to}}); }
  // `ways`: the settings for the first try, the second and so on.
  void tune_stream(int station, const std::vector<Profile>& ways);
  std::vector<Delivery> advance(double time);  // everything up to this time, in no particular order

  // For what it sends from now on. When simplified, nobody farther away than `useful_m` is told of it, though it is
  // still in their way.
  void tune(int station, const Profile& sender, double useful_m = 1e9) {
    Station& s = stations_[station];
    s.usual = voice(s, sender), s.usual.understood = std::min(s.usual.understood, useful_m);
  }
  // For thousands of stations: whoever is too far away to understand a packet hears it with the average strength for
  // the distance, without chance; and the path between two stations is calculated again only when they have moved.
  void simplify();
  double occupied(int station) const { return stations_[station].occupied; }  // s, how long it has heard the channel in use, itself included

  Budget budget(int from, int to) const;
  const Link& link(int station) const { return stations_[station].usual.link; }  // for what it sends
  double noise_mw(int from, int to) const { return stations_[from].usual.link.noise_mw(stations_[to].pose, stations_[to].antenna); }
  const Statistics& statistics() const { return statistics_; }
  const Profile& profile() const { return profile_; }

 private:
  int relay_every() const { return profile_.relay_every > 0 ? profile_.relay_every : 1 + (static_cast<int>(stations_.size()) - 2) / 25; }  // without the ground station

  struct Packet {
    uint64_t number;
    int origin, bytes, hops;
    bool relay{true};  // one of those that others may pass on
    bool stream{false};
    int to{-1}, tries{1};  // of a stream
  };
  struct Waiting {
    Packet packet;
    double since;
    int copies;  // heard from others while waiting
  };
  struct Voice {  // how a station sends
    Link link;
    double sent{0}, strength{0}, understood{1e9}, noticed{1e9};  // mW sent, and heard at 1 m; how far away it can be understood and noticed at most, m
  };
  struct Station {
    explicit Station(const Link& sender) : usual{sender} {}
    Voice usual;
    std::vector<Voice> stream;
    const Voice& speaks(const Packet& p) const { return p.stream && !stream.empty() ? stream[std::min<size_t>(p.tries, stream.size()) - 1] : usual; }
    Antenna antenna;
    Pose pose;
    bool sends{true}, hears{true}, transmitting{false};
    std::vector<Packet> queue, streaming;
    bool idle() const { return queue.empty() && streaming.empty(); }
    unsigned written{0};
    std::vector<Waiting> relays;          // to be passed on after a short wait
    double access{kNever};                // when it will transmit if nobody disturbs
    double quiet_since{-1};
    int busy{0}, slots{0};                // transmissions it hears now; back-off slots left
    int noises{0};                        // the same with its own
    double noise_since{0}, occupied{0};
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
    double start, end, strength{0};
    struct Receiver {
      int station;
      double power, own;  // mW received, and the sum of everything that overlapped
      bool deaf, sensed;
    };
    std::vector<Receiver> near;  // in the order of their numbers
    std::vector<int> far;        // cannot understand it, but wait for it
  };
  struct Channel {  // between two stations, the same in both directions
    double re{0}, im{0}, shadow{0};
    Vec3 between;
    bool fresh{true};
    double steady{0}, scattered{0};  // for 1 mW sent
    Vec3 calculated;                 // simplified: where they were then
  };
  static constexpr double kNever = 1e300, kCell = 20.0;
  static constexpr int kTries = 4;
  static constexpr size_t kStreaming = 64;
  static constexpr double kConfirm = 50e-6;  // s, a pause of 16 us and 14 bytes at 24 Mbit/s

  double host_delay() { return 1e-3 * std::max(0.0, profile_.host_delay_ms + profile_.host_jitter_ms * normal_(rng_)); }
  bool relay_helps(int station, int writer, double now) const;
  double received(int from, int to, const Voice& voice);
  double average(double strength, const Station& from, const Station& to) const;  // mW
  Voice voice(const Station& s, const Profile& p) const;
  void refresh_grid();
  template <class F>
  void around(int station, double metres, F&& f);  // all others, perhaps some that are farther away
  static void hears_noise(Station& s, double now) { if (s.noises++ == 0) s.noise_since = now; }
  static void noise_ends(Station& s, double now) { if (--s.noises == 0) s.occupied += now - s.noise_since; }
  void starts_at(int station, double time) { stations_[station].access = time, starts_.push({time, station}); }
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
  std::unordered_map<uint64_t, Channel> channels_;
  using Start = std::pair<double, int>;
  std::priority_queue<Start, std::vector<Start>, std::greater<>> starts_;  // some of them are out of date
  // simplified: who is where
  bool simple_{false}, moved_{true};
  Vec3 corner_;
  int columns_{1}, rows_{1};
  std::vector<int> cell_begin_, cell_members_;
  Statistics statistics_;
};

}  // namespace radio

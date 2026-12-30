#include "ether.hpp"

#include <algorithm>

namespace radio {

Ether::Ether(Profile profile, Environment environment, uint64_t seed)
    : profile_(std::move(profile)), env_(std::move(environment)), link_(profile_, env_), rng_(seed) {}

int Ether::add_station(const Antenna& antenna, const Pose& pose, const Profile* sender) {
  Station s{sender ? Link(*sender, env_) : link_};
  s.antenna = antenna, s.pose = pose, moved_ = true;
  s.usual = voice(s, s.usual.link.profile());
  stations_.push_back(std::move(s));
  statistics_.station_airtime.push_back(0);
  return static_cast<int>(stations_.size()) - 1;
}

Budget Ether::budget(int from, int to) const {
  return stations_[from].usual.link.budget(stations_[from].pose, stations_[from].antenna, stations_[to].pose, stations_[to].antenna);
}

void Ether::simplify() {
  simple_ = true;
  channels_.reserve(200 * stations_.size());
}

Ether::Voice Ether::voice(const Station& s, const Profile& p) const {
  Voice v{Link(p, env_)};
  const double at_1m = p.power_dbm(s.antenna) + s.antenna.peak_dbi + 2.15 - env_.extra_loss_db - 20 * std::log10(4 * 3.14159265358979 / v.link.wavelength());
  const auto distance = [&](double dbm) { return std::pow(10.0, (at_1m - dbm) / (10 * env_.path_exponent)); };
  v.sent = from_db(p.power_dbm(s.antenna)), v.strength = from_db(at_1m), v.understood = distance(p.sensitivity_dbm - 2), v.noticed = distance(profile_.sense_dbm);
  return v;
}

void Ether::tune_stream(int station, const std::vector<Profile>& ways) {
  auto& s = stations_[station];
  s.stream.clear();
  for (const auto& p : ways) s.stream.push_back(voice(s, p));
}

double Ether::average(double strength, const Station& from, const Station& to) const {
  const Vec3 d = from.pose.position - to.pose.position;
  const double d2 = std::max(1.0, d.dot(d));
  return strength / d2 * std::exp(static_cast<float>(1 - 0.5 * env_.path_exponent) * std::log(static_cast<float>(d2)));
}

void Ether::refresh_grid() {
  moved_ = false;
  Vec3 low{1e18, 1e18, 0}, high{-1e18, -1e18, 0};
  for (const auto& s : stations_) {
    low.x = std::min(low.x, s.pose.position.x), low.y = std::min(low.y, s.pose.position.y);
    high.x = std::max(high.x, s.pose.position.x), high.y = std::max(high.y, s.pose.position.y);
  }
  corner_ = low;
  columns_ = std::min(500, static_cast<int>((high.x - low.x) / kCell) + 1), rows_ = std::min(500, static_cast<int>((high.y - low.y) / kCell) + 1);
  const auto cell = [&](const Station& s) {
    return std::min(rows_ - 1, static_cast<int>((s.pose.position.y - low.y) / kCell)) * columns_ + std::min(columns_ - 1, static_cast<int>((s.pose.position.x - low.x) / kCell));
  };
  cell_begin_.assign(columns_ * rows_ + 1, 0), cell_members_.resize(stations_.size());
  for (const auto& s : stations_) ++cell_begin_[cell(s) + 1];
  for (size_t k = 1; k < cell_begin_.size(); ++k) cell_begin_[k] += cell_begin_[k - 1];
  auto next = cell_begin_;
  for (size_t i = 0; i < stations_.size(); ++i) cell_members_[next[cell(stations_[i])]++] = static_cast<int>(i);
}

template <class F>
void Ether::around(int i, double metres, F&& f) {
  const Vec3 at = stations_[i].pose.position - corner_;
  const auto index = [](double metres, int most) { return std::clamp(static_cast<int>(std::floor(metres / kCell)), 0, most - 1); };
  for (int row = index(at.y - metres, rows_); row <= index(at.y + metres, rows_); ++row)
    for (int k = cell_begin_[row * columns_ + index(at.x - metres, columns_)]; k < cell_begin_[row * columns_ + index(at.x + metres, columns_) + 1]; ++k)
      if (cell_members_[k] != i) f(cell_members_[k]);
}

// Power in mW with slow and fast fading. The chance part belongs to the pair of stations and changes with their movement.
double Ether::received(int from, int to, const Voice& voice) {
  const int low = std::min(from, to), high = std::max(from, to);
  Channel& c = channels_[static_cast<uint64_t>(low) << 32 | static_cast<uint32_t>(high)];
  const Vec3 between = stations_[high].pose.position - stations_[low].pose.position;
  if (!simple_ || c.fresh || (between - c.calculated).norm() > 0.3) {
    const Budget b = budget(from, to);
    const double sent = stations_[from].usual.link.profile().power_dbm(stations_[from].antenna);
    // Scattered waves come from all around, so they also reach an antenna that points its hole at the sender.
    c.steady = from_db(b.power_dbm - sent), c.scattered = from_db(-b.free_space_db - env_.rice_k_db), c.calculated = between;
  }
  const double moved = c.fresh ? 1e9 : (between - c.between).norm();
  const double fast = std::exp(-moved / (0.4 * link_.wavelength())), slow = std::exp(-moved / env_.shadow_distance);
  const auto step = [&](double& value, double keep) { value = keep * value + std::sqrt(1 - keep * keep) * normal_(rng_); };
  step(c.re, fast), step(c.im, fast), step(c.shadow, slow);
  c.between = between, c.fresh = false;
  const double spread = std::sqrt(0.5 * c.scattered), re = std::sqrt(c.steady) + spread * c.re, im = spread * c.im;
  return voice.sent * (re * re + im * im) * from_db(env_.shadow_db * c.shadow);
}

// Whether somebody we hear is probably out of the writer's reach and in ours.
bool Ether::relay_helps(int station, int writer, double now) const {
  if (profile_.relay_beyond_m <= 0) return true;
  const auto apart = [&](int a, int b) { return (stations_[a].pose.position - stations_[b].pose.position).norm(); };
  for (const auto& [other, time] : stations_[station].heard)
    if (other != writer && now - time < 2.0 && apart(writer, other) > profile_.relay_beyond_m && apart(station, other) < apart(writer, other)) return true;
  return false;
}

void Ether::accept(const Arrival& a) {
  Station& s = stations_[a.station];
  if (!s.sends) return;
  if (a.packet.stream) {
    if (s.streaming.size() >= kStreaming) ++statistics_.dropped, s.streaming.erase(s.streaming.begin());
    s.streaming.push_back(a.packet);
    return plan(a.station, a.time);
  }
  if (static_cast<int>(s.queue.size()) >= profile_.queue) {
    ++statistics_.dropped;
    s.queue.erase(s.queue.begin());  // old news is worthless
  }
  s.queue.push_back(a.packet);
  s.queue.back().relay = s.written++ % static_cast<unsigned>(relay_every()) == 0;
  plan(a.station, a.time);
}

// Decide when a station with something to say will say it.
void Ether::plan(int i, double now) {
  Station& s = stations_[i];
  if (s.idle() || s.transmitting || s.access < kNever) return;
  if (profile_.access == Access::Tdma) {
    const double slot = profile_.airtime(profile_.tdma_bytes) + profile_.tdma_guard_us * 1e-6;
    const double frame = slot * static_cast<double>(stations_.size());
    double at = std::floor(now / frame) * frame + i * slot;
    if (at < now) at += frame;
    starts_at(i, at);
    return;
  }
  if (s.busy) return;  // continues when the channel is free
  const double gap = profile_.gap_us * 1e-6;
  starts_at(i, std::max(now, s.quiet_since + gap + s.slots * profile_.slot_us * 1e-6));
}

void Ether::start(int i, double now) {
  Station& s = stations_[i];
  s.access = kNever, s.transmitting = true;
  hears_noise(s, now);
  Transmission t;
  auto& waiting = s.queue.empty() ? s.streaming : s.queue;
  t.station = i, t.packet = waiting.front(), t.start = now;
  waiting.erase(waiting.begin());
  const Voice& voice = s.speaks(t.packet);
  t.strength = voice.strength, t.end = now + voice.link.profile().airtime(t.packet.bytes) + (t.packet.stream ? kConfirm : 0);
  const double sense = from_db(profile_.sense_dbm);
  const auto notices = [&](Station& r, double power) {
    if (profile_.access != Access::Csma || power < sense) return false;
    if (r.access < now + profile_.sense_delay_us * 1e-6) return false;  // too late to notice
    hears_noise(r, now);
    if (r.busy++ == 0 && r.access < kNever) {  // freeze the back-off
      const double left = (r.access - now) / (profile_.slot_us * 1e-6);
      r.slots = r.slots > 0 ? std::clamp(static_cast<int>(std::ceil(left)), 1, r.slots)
                            : static_cast<int>(uniform_(rng_) * (profile_.contention_window + 1));
      r.access = kNever;
    }
    return true;
  };
  const auto receive = [&](int j) {
    const double power = received(i, j, voice);
    t.near.push_back({j, power, 0, stations_[j].transmitting, notices(stations_[j], power)});
  };
  if (!simple_) {
    t.near.reserve(stations_.size());
    for (int j = 0; j < static_cast<int>(stations_.size()); ++j)
      if (j != i) receive(j);
  } else {
    if (moved_) refresh_grid();
    std::vector<int> near;
    const double understood2 = voice.understood * voice.understood, noticed2 = voice.noticed * voice.noticed;
    around(i, std::max(voice.understood, voice.noticed), [&](int j) {
      const Vec3 d = stations_[j].pose.position - s.pose.position;
      const double d2 = d.dot(d);
      if (d2 < understood2) near.push_back(j);
      else if (d2 < noticed2 && notices(stations_[j], average(voice.strength, s, stations_[j]))) t.far.push_back(j);
    });
    std::sort(near.begin(), near.end());
    t.near.reserve(near.size());
    for (const int j : near) receive(j);
  }
  // What one transmission adds where the other one is received.
  const auto disturb = [&](Transmission& at, const Transmission& by) {
    auto known = by.near.begin();
    for (auto& r : at.near) {
      if (r.station == by.station) {
        r.deaf = true;
        continue;
      }
      while (known != by.near.end() && known->station < r.station) ++known;
      r.own += known != by.near.end() && known->station == r.station ? known->power : average(by.strength, stations_[by.station], stations_[r.station]);
    }
  };
  for (auto& other : active_) disturb(other, t), disturb(t, other);
  const double length = t.end - t.start;
  statistics_.airtime += length, statistics_.station_airtime[i] += length;
  ++(t.packet.hops ? statistics_.relayed : statistics_.sent);
  active_.push_back(std::move(t));
}

void Ether::finish(size_t index, std::vector<Delivery>& out) {
  const Transmission t = std::move(active_[index]);
  active_.erase(active_.begin() + static_cast<long>(index));
  const double now = t.end;
  Station& s = stations_[t.station];
  s.transmitting = false, s.quiet_since = std::max(s.quiet_since, now);
  noise_ends(s, now);
  s.slots = static_cast<int>(uniform_(rng_) * (profile_.contention_window + 1));
  std::vector<int> free{t.station};  // may go on now
  const auto quiet = [&](int j) {
    noise_ends(stations_[j], now);
    if (--stations_[j].busy == 0) stations_[j].quiet_since = now, free.push_back(j);
  };
  for (const int j : t.far) quiet(j);
  const Link& link = s.speaks(t.packet).link;
  bool confirmed = !t.packet.stream;
  for (const auto& [j, strength, own, deaf, sensed] : t.near) {
    Station& r = stations_[j];
    if (sensed) quiet(j);
    if (!r.hears) continue;
    if (deaf) {
      ++statistics_.busy;
      continue;
    }
    const double noise = link.noise_mw(r.pose, r.antenna), chance = uniform_(rng_);
    if (chance < link.packet_loss_mw(strength, noise, own, t.packet.bytes)) {
      ++(chance < link.packet_loss_mw(strength, noise, 0, t.packet.bytes) ? statistics_.weak : statistics_.collided);
      continue;
    }
    ++statistics_.received;
    if (j == t.packet.to) confirmed = true;
    if (profile_.relay_hops > 0) r.heard[t.station] = now;
    if (j == t.packet.origin) continue;
    for (auto& w : r.relays)
      if (w.packet.origin == t.packet.origin && w.packet.number == t.packet.number) ++w.copies;
    if (profile_.relay_hops > 0) {
      if (!r.seen.insert({t.packet.origin, t.packet.number}).second) continue;  // a copy
      if (r.seen.size() > 4096) r.seen.erase(r.seen.begin(), r.seen.end()), r.seen.insert({t.packet.origin, t.packet.number});
      if (t.packet.relay && t.packet.hops < profile_.relay_hops && r.sends && relay_helps(j, t.packet.origin, now)) {
        Packet p = t.packet;
        ++p.hops;
        r.relays.push_back({p, now + uniform_(rng_) * profile_.relay_wait_ms * 1e-3, 1});
      }
    }
    out.push_back({t.packet.origin, j, t.packet.number, now + host_delay(), to_db(strength), t.packet.hops});
  }
  if (!confirmed && t.packet.tries < kTries) s.streaming.insert(s.streaming.begin(), t.packet), ++s.streaming.front().tries;
  for (const int j : free) plan(j, now);
}

std::vector<Delivery> Ether::advance(double time) {
  std::vector<Delivery> out;
  while (true) {
    double next = time;
    int starts = -1, relays = -1;
    size_t ends = active_.size();
    for (size_t k = 0; k < active_.size(); ++k)
      if (active_[k].end <= next) next = active_[k].end, ends = k;
    while (!starts_.empty() && stations_[starts_.top().second].access != starts_.top().first) starts_.pop();
    if (!starts_.empty() && starts_.top().first < next) next = starts_.top().first, starts = starts_.top().second, ends = active_.size();
    if (profile_.relay_hops > 0)
      for (size_t i = 0; i < stations_.size(); ++i)
        for (const auto& w : stations_[i].relays)
          if (w.since < next) next = w.since, relays = static_cast<int>(i), starts = -1, ends = active_.size();
    if (!arrivals_.empty() && arrivals_.top().time < next) {
      const Arrival a = arrivals_.top();
      arrivals_.pop();
      accept(a);
      continue;
    }
    if (ends < active_.size()) {
      finish(ends, out);
    } else if (relays >= 0) {
      Station& s = stations_[relays];
      const auto w = std::min_element(s.relays.begin(), s.relays.end(), [](const Waiting& a, const Waiting& b) { return a.since < b.since; });
      const Waiting due = *w;
      s.relays.erase(w);
      if (due.copies < profile_.relay_enough + 1 && s.sends && static_cast<int>(s.queue.size()) < profile_.queue) s.queue.push_back(due.packet), plan(relays, next);
    } else if (starts >= 0) {
      if (stations_[starts].sends && !stations_[starts].idle()) start(starts, next);
      else stations_[starts].access = kNever, stations_[starts].queue.clear(), stations_[starts].streaming.clear();
    } else {
      return out;
    }
  }
}

}  // namespace radio

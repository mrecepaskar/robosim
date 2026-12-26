#include "ether.hpp"

#include <algorithm>

namespace radio {

Ether::Ether(Profile profile, Environment environment, uint64_t seed)
    : profile_(std::move(profile)), env_(std::move(environment)), link_(profile_, env_), rng_(seed) {}

int Ether::add_station(const Antenna& antenna, const Pose& pose, const Profile* sender) {
  Station s{sender ? Link(*sender, env_) : link_};
  s.antenna = antenna, s.pose = pose;
  stations_.push_back(std::move(s));
  statistics_.station_airtime.push_back(0);
  return static_cast<int>(stations_.size()) - 1;
}

Budget Ether::budget(int from, int to) const {
  return stations_[from].link.budget(stations_[from].pose, stations_[from].antenna, stations_[to].pose, stations_[to].antenna);
}

// Power in mW with slow and fast fading. The chance part belongs to the pair of stations and changes with their movement.
double Ether::received(int from, int to) {
  const Budget b = budget(from, to);
  Channel& c = channels_[{std::min(from, to), std::max(from, to)}];
  const Vec3 between = stations_[std::max(from, to)].pose.position - stations_[std::min(from, to)].pose.position;
  const double moved = c.fresh ? 1e9 : (between - c.between).norm();
  const double fast = std::exp(-moved / (0.4 * link_.wavelength())), slow = std::exp(-moved / env_.shadow_distance);
  const auto step = [&](double& value, double keep) { value = keep * value + std::sqrt(1 - keep * keep) * normal_(rng_); };
  step(c.re, fast), step(c.im, fast), step(c.shadow, slow);
  c.between = between, c.fresh = false;
  // Scattered waves come from all around, so they also reach an antenna that points its hole at the sender.
  const double steady = from_db(b.power_dbm);
  const double scattered = from_db(stations_[from].link.profile().power_dbm(stations_[from].antenna) - b.free_space_db - env_.rice_k_db);
  const double re = std::sqrt(steady) + std::sqrt(0.5 * scattered) * c.re, im = std::sqrt(0.5 * scattered) * c.im;
  return (re * re + im * im) * from_db(env_.shadow_db * c.shadow);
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
  if (s.queue.empty() || s.transmitting || s.access < kNever) return;
  if (profile_.access == Access::Tdma) {
    const double slot = profile_.airtime(profile_.tdma_bytes) + profile_.tdma_guard_us * 1e-6;
    const double frame = slot * static_cast<double>(stations_.size());
    double at = std::floor(now / frame) * frame + i * slot;
    if (at < now) at += frame;
    s.access = at;
    return;
  }
  if (s.busy) return;  // continues when the channel is free
  const double gap = profile_.gap_us * 1e-6;
  s.access = std::max(now, s.quiet_since + gap + s.slots * profile_.slot_us * 1e-6);
}

void Ether::start(int i, double now) {
  Station& s = stations_[i];
  s.access = kNever, s.transmitting = true;
  Transmission t;
  t.station = i, t.packet = s.queue.front(), t.start = now, t.end = now + s.link.profile().airtime(t.packet.bytes);
  s.queue.erase(s.queue.begin());
  const size_t n = stations_.size();
  t.power.assign(n, 0), t.own.assign(n, 0), t.deaf.assign(n, false), t.sensed.assign(n, false);
  const double sense = from_db(profile_.sense_dbm);
  for (size_t j = 0; j < n; ++j) {
    Station& r = stations_[j];
    if (static_cast<int>(j) == i) continue;
    t.power[j] = received(i, static_cast<int>(j));
    t.deaf[j] = r.transmitting;
    if (profile_.access != Access::Csma || t.power[j] < sense) continue;
    if (r.access < now + profile_.sense_delay_us * 1e-6) continue;  // too late to notice
    t.sensed[j] = true;
    if (r.busy++ == 0 && r.access < kNever) {  // freeze the back-off
      const double left = (r.access - now) / (profile_.slot_us * 1e-6);
      r.slots = r.slots > 0 ? std::clamp(static_cast<int>(std::ceil(left)), 1, r.slots)
                            : static_cast<int>(uniform_(rng_) * (profile_.contention_window + 1));
      r.access = kNever;
    }
  }
  for (auto& other : active_) {
    other.deaf[i] = true;
    for (size_t j = 0; j < n; ++j) other.own[j] += t.power[j], t.own[j] += other.power[j];
  }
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
  s.slots = static_cast<int>(uniform_(rng_) * (profile_.contention_window + 1));
  for (size_t j = 0; j < stations_.size(); ++j) {
    Station& r = stations_[j];
    if (static_cast<int>(j) == t.station) continue;
    if (t.sensed[j] && --r.busy == 0) r.quiet_since = now;
    if (!r.hears) continue;
    if (t.deaf[j]) {
      ++statistics_.busy;
      continue;
    }
    const double noise = s.link.noise_mw(r.pose, r.antenna), power = to_db(t.power[j]), chance = uniform_(rng_);
    if (chance < s.link.packet_loss(power, noise, t.own[j], t.packet.bytes)) {
      ++(chance < s.link.packet_loss(power, noise, 0, t.packet.bytes) ? statistics_.weak : statistics_.collided);
      continue;
    }
    ++statistics_.received;
    r.heard[t.station] = now;
    if (static_cast<int>(j) == t.packet.origin) continue;
    for (auto& w : r.relays)
      if (w.packet.origin == t.packet.origin && w.packet.number == t.packet.number) ++w.copies;
    if (profile_.relay_hops > 0) {
      if (!r.seen.insert({t.packet.origin, t.packet.number}).second) continue;  // a copy
      if (r.seen.size() > 4096) r.seen.erase(r.seen.begin(), r.seen.end()), r.seen.insert({t.packet.origin, t.packet.number});
      if (t.packet.relay && t.packet.hops < profile_.relay_hops && r.sends && relay_helps(static_cast<int>(j), t.packet.origin, now)) {
        Packet p = t.packet;
        ++p.hops;
        r.relays.push_back({p, now + uniform_(rng_) * profile_.relay_wait_ms * 1e-3, 1});
      }
    }
    out.push_back({t.packet.origin, static_cast<int>(j), t.packet.number,
                   now + host_delay(), power, t.packet.hops});
  }
  for (size_t j = 0; j < stations_.size(); ++j) plan(static_cast<int>(j), now);
}

std::vector<Delivery> Ether::advance(double time) {
  std::vector<Delivery> out;
  while (true) {
    double next = time;
    int starts = -1, relays = -1;
    size_t ends = active_.size();
    for (size_t k = 0; k < active_.size(); ++k)
      if (active_[k].end <= next) next = active_[k].end, ends = k;
    for (size_t i = 0; i < stations_.size(); ++i) {
      if (stations_[i].access < next) next = stations_[i].access, starts = static_cast<int>(i), relays = -1, ends = active_.size();
      for (const auto& w : stations_[i].relays)
        if (w.since < next) next = w.since, relays = static_cast<int>(i), starts = -1, ends = active_.size();
    }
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
      if (stations_[starts].sends && !stations_[starts].queue.empty()) start(starts, next);
      else stations_[starts].access = kNever, stations_[starts].queue.clear();
    } else {
      return out;
    }
  }
}

}  // namespace radio

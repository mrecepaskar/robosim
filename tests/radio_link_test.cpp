// The model against text-book results and data sheet values.
#include <gtest/gtest.h>

#include "../src/radio/ether.hpp"
#include "../src/radio/profiles.hpp"

using namespace radio;

namespace {
Environment empty_space() {
  Environment e;
  e.path_exponent = 2, e.ground = false, e.rice_k_db = 100, e.shadow_db = 0;
  return e;
}
Pose at(double x, double y, double z, Quat q = {}) { return {{x, y, z}, q, false}; }
Quat roll(double deg) { return {std::cos(deg * M_PI / 360), std::sin(deg * M_PI / 360), 0, 0}; }
Quat pitch(double deg) { return {std::cos(deg * M_PI / 360), 0, std::sin(deg * M_PI / 360), 0}; }
Antenna centred() {
  Antenna a;
  a.position = {0, 0, 0};
  return a;
}
struct Count {
  double loss, collided;
};
// Every station sends ten packets a second at a random phase. Loss is counted at `listener`, or everywhere.
Count chatter(Ether& ether, int stations, double seconds, int listener = -1) {
  std::mt19937_64 rng(5);
  std::vector<double> next(stations);
  for (auto& x : next) x = std::uniform_real_distribution<double>(0, 0.1)(rng);
  size_t sent = 0, got = 0, wanted = 0;
  for (double t = 0; t < seconds; t += 0.001) {
    for (int i = 0; i < stations; ++i)
      if (i != listener && t + 0.001 > next[i]) ether.send(i, sent++, 63, next[i]), next[i] += 0.1, wanted += listener >= 0 ? 1 : stations - 1;
    for (const auto& d : ether.advance(t + 0.001)) got += listener < 0 || d.to == listener;
  }
  return {1 - got / static_cast<double>(wanted), static_cast<double>(ether.statistics().collided)};
}
}  // namespace

TEST(Radio, FreeSpace) {
  const Link link(find_profile("esp32c5_1m"), empty_space());
  const Budget b = link.budget(at(0, 0, 50), centred(), at(1000, 0, 50), centred());
  EXPECT_NEAR(b.free_space_db, 100.20, 0.02);  // 20 log10(4 pi d / lambda)
  // The law allows 100 mW EIRP, so the module sends 17.85 dBm into a 2.15 dBi antenna.
  EXPECT_NEAR(b.power_dbm, 20 - 100.20 + 2.15, 0.02);
  Environment worse = empty_space();
  worse.extra_loss_db = 12;
  EXPECT_NEAR(Link(find_profile("esp32c5_1m"), worse).budget(at(0, 0, 50), centred(), at(1000, 0, 50), centred()).power_dbm, b.power_dbm - 12, 1e-6);
}

TEST(Radio, DipolePattern) {
  const Antenna a = centred();
  EXPECT_NEAR(to_db(dipole_gain(a, 1.0)), 2.15, 1e-6);
  EXPECT_NEAR(to_db(dipole_gain(a, std::sqrt(0.5))), 2.15 - 4.04, 0.02);
  EXPECT_NEAR(to_db(dipole_gain(a, 0.0)), 2.15 - 20, 1e-6);
  double sum = 0;  // no antenna radiates more than it gets: the mean over the sphere is 0 dBi
  for (double t = 0.0005; t < M_PI; t += 0.001) sum += dipole_gain(a, std::sin(t)) * std::sin(t) * 0.001 / 2;
  EXPECT_NEAR(to_db(sum), 0, 0.05);
}

TEST(Radio, TiltTurnsPatternAndPolarisation) {
  const Link link(find_profile("esp32c5_1m"), empty_space());
  const auto power = [&](Quat q) { return link.budget(at(0, 0, 50, q), centred(), at(100, 0, 50), centred()).power_dbm; };
  const double level = power({});
  EXPECT_NEAR(power(roll(60)) - level, to_db(0.25 + 0.75 * from_db(-18)), 0.05);  // across: only the polarisation turns
  EXPECT_NEAR(power(roll(90)) - level, -18, 0.05);                   // the cross-polar floor
  EXPECT_NEAR(power(pitch(45)) - level, -4.04, 0.05);                // towards: only the pattern
  EXPECT_NEAR(power(pitch(90)) - level, -20, 0.05);                     // the hole
}

TEST(Radio, AirframeCastsShadow) {
  const Link link(find_profile("esp32c5_1m"), empty_space());
  Pose low = at(0, 0, 50), high = at(100, 0, 150);
  low.airframe = high.airframe = true;
  const Budget b = link.budget(low, centred(), high, centred());  // up out of the lower one, down through the upper one
  EXPECT_NEAR(b.body_db, 10, 1e-6);
  EXPECT_LT(link.budget(low, centred(), {{100, 0, 50}, {}, true}, centred()).body_db, 2);
}

TEST(Radio, GroundReflection) {
  Environment e = empty_space();
  e.ground = true, e.ground_roughness = 0;
  const Link link(find_profile("esp32c5_1m"), e);
  // Far away over the ground the signal falls with the fourth power: h1^2 h2^2 / d^4.
  const Budget far = link.budget(at(0, 0, 2), centred(), at(20000, 0, 2), centred());
  EXPECT_NEAR(far.power_dbm, 17.85 + 4.3 - (40 * std::log10(20000.0) - 20 * std::log10(4.0)), 1.0);
  // Nearer it swings between extinction and up to 6 dB more.
  double low = 0, high = 0;
  for (double d = 50; d < 1000; d += 0.5) {
    const double g = link.budget(at(0, 0, 10), centred(), at(d, 0, 10), centred()).ground_db;
    low = std::min(low, g), high = std::max(high, g);
  }
  EXPECT_LT(low, -8);
  EXPECT_GT(high, 3);
  EXPECT_LT(high, 6.03);
}

TEST(Radio, SameInBothDirections) {
  Environment e;
  const Link link(find_profile("esp32c5_6m"), e);
  const Pose a{{0, 0, 12}, pitch(20)}, b{{300, 40, 30}, roll(-15)};
  EXPECT_NEAR(link.budget(a, {}, b, {}).power_dbm, link.budget(b, {}, a, {}).power_dbm, 1e-6);
}

TEST(Radio, DataSheetSensitivity) {
  for (const auto& p : profiles()) {
    const Link link(p, {});
    const double noise = from_db(link.thermal_noise_dbm());
    const int payload = static_cast<int>(p.reference_bytes) - p.overhead_bytes;
    EXPECT_NEAR(link.packet_loss(p.sensitivity_dbm, noise, 0, payload), p.reference_loss, 1e-3) << p.name;
    EXPECT_LT(link.packet_loss(p.sensitivity_dbm + 3, noise, 0, std::min(payload, 63)), 1e-3) << p.name;
    EXPECT_GT(link.packet_loss(p.sensitivity_dbm - 5, noise, 0, 63), 0.9) << p.name;
    // A collision: survived when stronger by the capture margin, lost when equal.
    EXPECT_LT(link.packet_loss(-60, noise, from_db(-60 - p.capture_db - 2), 63), 0.05) << p.name;
    EXPECT_GT(link.packet_loss(-60, noise, from_db(-60), 63), 0.95) << p.name;
  }
}

TEST(Radio, Airtime) {
  EXPECT_NEAR(find_profile("esp32c5_1m").airtime(63), 1.04e-3, 1e-6);
  EXPECT_NEAR(find_profile("esp32c5_6m").airtime(63), 0.167e-3, 2e-6);
}

TEST(Radio, FadingKeepsTheMean) {
  Environment e = empty_space();
  e.rice_k_db = 6;
  Ether ether(find_profile("esp32c5_1m"), e);
  ether.add_station(centred(), at(0, 0, 50)), ether.add_station(centred(), at(100, 0, 50));
  const double expected = from_db(ether.budget(0, 1).power_dbm) + from_db(17.85 - ether.budget(0, 1).free_space_db - 6);
  double sum = 0, square = 0;
  int n = 0;
  for (int i = 0; i < 20000; ++i) {
    ether.move(1, at(100, i % 2 ? 1 : -1, 50));
    ether.send(0, i, 63, i * 0.1);
    for (const auto& d : ether.advance((i + 1) * 0.1)) {
      const double x = from_db(d.power_dbm);
      sum += x, square += x * x, ++n;
    }
  }
  EXPECT_EQ(n, 20000);
  EXPECT_NEAR(sum / n / expected, 1, 0.02);
  EXPECT_GT(square / n / (sum / n * sum / n), 1.1);
}

TEST(Radio, BusyChannel) {
  // A hundred drones fill the channel at 1 Mbit/s, not at 6.
  double loss[2];
  int k = 0;
  for (const char* name : {"esp32c5_1m", "esp32c5_6m"}) {
    Ether ether(find_profile(name), {}, 3);
    for (int i = 0; i < 100; ++i) ether.add_station({}, {{i % 10 * 8.0, i / 10 * 8.0, 30}, {}});
    loss[k++] = chatter(ether, 100, 10).loss;
    EXPECT_LE(ether.statistics().airtime, 13.0);
  }
  EXPECT_GT(loss[0], 0.2);
  EXPECT_LT(loss[1], 0.05);
}

TEST(Radio, HiddenStations) {
  // Two groups that cannot hear each other, one listener between them.
  double loss[2];
  int k = 0;
  for (double side : {50.0, 3500.0}) {
    Ether ether(find_profile("esp32c5_1m"), empty_space(), 3);
    for (int i = 0; i < 20; ++i) ether.add_station(centred(), at((i % 2 ? 1 : -1) * side, i * 3.0, 50));
    ether.add_station(centred(), at(0, 30, 50));
    loss[k++] = chatter(ether, 21, 30, 20).loss;
  }
  EXPECT_LT(loss[0], 0.03);
  EXPECT_GT(loss[1], 0.08);
}

TEST(Radio, TimeSlotsDoNotCollide) {
  Ether ether(find_profile("esp32c5_6m_tdma"), empty_space(), 3);
  for (int i = 0; i < 100; ++i) ether.add_station(centred(), at(i % 10 * 8.0, i / 10 * 8.0, 50));
  const Count c = chatter(ether, 100, 10);
  EXPECT_EQ(c.collided, 0);
  EXPECT_LT(c.loss, 0.01);
  for (int i = 0; i < 100; ++i) ether.send(i, 1000000 + i, i % 2 ? 63 : 250, 10.5);  // long and short ones together
  ether.advance(12);
  EXPECT_EQ(ether.statistics().collided, 0u);
}

TEST(Radio, Jammer) {
  Environment e = empty_space();
  e.interferers.push_back({{100, 5, 50}, 20});
  const Link quiet(find_profile("esp32c5_6m"), empty_space()), loud(find_profile("esp32c5_6m"), e);
  const Pose a = at(0, 0, 50), b = at(100, 0, 50);
  const double power = quiet.budget(a, centred(), b, centred()).power_dbm;
  EXPECT_LT(quiet.packet_loss(power, quiet.noise_mw(b, centred()), 0, 63), 1e-6);
  EXPECT_GT(loud.packet_loss(power, loud.noise_mw(b, centred()), 0, 63), 0.99);
}

TEST(Radio, RelayReachesFurther) {
  for (int hops : {0, 2}) {
    Profile p = find_profile("esp32c5_6m");
    p.relay_hops = hops;
    Ether ether(p, empty_space(), 3);  // free-space range is about 8 km
    for (int i = 0; i < 3; ++i) ether.add_station(centred(), at(i * 6000.0, 0, 50));
    int got = 0, copies = 0;
    std::set<uint64_t> seen;
    for (int i = 0; i < 200; ++i) {
      ether.send(0, i, 63, i * 0.1);
      for (const auto& d : ether.advance((i + 1) * 0.1))
        if (d.to == 2) ++got, copies += !seen.insert(d.packet).second;
    }
    EXPECT_EQ(copies, 0);
    if (hops) {
      EXPECT_GT(got, 190);
    } else {
      EXPECT_LT(got, 10);
    }
  }
}

TEST(Radio, RelaysWaitTheirTurn) {
  // Five stations next to each other, three percent of the channel in use: passing everything on must cost little.
  Profile p = find_profile("esp32c5_6m");
  p.relay_hops = 1, p.relay_every = 1, p.relay_wait_ms = 12;
  Ether ether(p, empty_space(), 3);
  for (int i = 0; i < 5; ++i) ether.add_station(centred(), at(i * 10.0, 0, 50));
  EXPECT_LT(chatter(ether, 5, 60).loss, 0.02);
  EXPECT_LT(ether.statistics().collided + ether.statistics().busy, ether.statistics().received / 20);
}

TEST(Radio, RelayOnlyWhenNeeded) {
  Profile p = find_profile("esp32c5_6m");
  p.relay_hops = 1, p.relay_every = 1, p.relay_wait_ms = 12, p.relay_beyond_m = 1000;
  for (double step : {100.0, 6000.0}) {  // all in reach of each other, or the ends out of reach
    Ether ether(p, empty_space(), 3);
    for (int i = 0; i < 3; ++i) ether.add_station(centred(), at(i * step, 0, 50));
    int got = 0;
    for (int i = 0; i < 200; ++i) {
      for (int k = 0; k < 3; ++k) ether.send(k, 3 * i + k, 63, i * 0.1 + k * 0.03);
      for (const auto& d : ether.advance((i + 1) * 0.1)) got += d.from == 0 && d.to == 2;
    }
    EXPECT_GT(got, 185) << step;
    if (step < 1000) {
      EXPECT_EQ(ether.statistics().relayed, 0u);
    } else {
      EXPECT_GT(ether.statistics().relayed, 300u);
    }
  }
}

TEST(Radio, RelayOnlySomePackets) {  // a chain whose ends cannot hear each other
  Profile p = find_profile("esp32c5_6m");
  p.relay_hops = 1, p.relay_every = 4;
  Ether ether(p, empty_space(), 3);
  for (int i = 0; i < 3; ++i) ether.add_station(centred(), at(i * 6000.0, 0, 50));
  std::vector<int> got;
  for (int i = 0; i < 200; ++i) {
    ether.send(0, i, 63, i * 0.1);
    for (const auto& d : ether.advance((i + 1) * 0.1))
      if (d.to == 2) got.push_back(static_cast<int>(d.packet));
  }
  EXPECT_NEAR(static_cast<double>(got.size()), 200 / p.relay_every, 5);
  for (int k : got) EXPECT_EQ(k % p.relay_every, 0);
}

TEST(Radio, SilentAndDeafStations) {
  Ether ether(find_profile("esp32c5_6m"), empty_space(), 3);
  for (int i = 0; i < 3; ++i) ether.add_station(centred(), at(i * 10.0, 0, 50));
  ether.enable(1, false, true), ether.enable(2, true, false);
  ether.send(0, 1, 63, 0), ether.send(1, 2, 63, 0.05), ether.send(2, 3, 63, 0.1);
  const auto got = ether.advance(1);
  EXPECT_EQ(got.size(), 3u);  // 0 to 1, 2 to 0 and 2 to 1
  for (const auto& d : got) EXPECT_TRUE(d.from != 1 && d.to != 2);
}

TEST(Radio, LoraAirtime) {  // symbols of the data sheet's formula times 0.512 ms
  const Profile p = find_profile("sx1262_lora_sf7");
  EXPECT_NEAR(p.airtime(20), (12.25 + 43) * 0.512e-3, 1.5e-3);
  EXPECT_NEAR(p.airtime(32), (12.25 + 58) * 0.512e-3, 1.5e-3);
}

TEST(Radio, SlowSenderReachesFurther) {
  const Profile slow = find_profile("esp32c5_1m");
  const double kFar = 14000;
  Ether ether(find_profile("esp32c5_6m"), empty_space(), 3);
  ether.add_station(centred(), at(0, 0, 50)), ether.add_station(centred(), at(kFar, 0, 50), &slow);
  int there = 0, back = 0;
  for (int i = 0; i < 500; ++i) {
    ether.send(0, 2 * i, 63, i * 0.1), ether.send(1, 2 * i + 1, 63, i * 0.1 + 0.05);
    for (const auto& d : ether.advance((i + 1) * 0.1)) ++(d.from == 0 ? there : back);
  }
  EXPECT_GT(back, there + 50);  // the same way, but 1 Mbit/s needs less power
  EXPECT_NEAR(ether.statistics().station_airtime[1] / ether.statistics().station_airtime[0], slow.airtime(63) / find_profile("esp32c5_6m").airtime(63), 0.01);
}

TEST(Radio, StreamGivesWayAndTriesAgain) {
  Ether ether(find_profile("esp32c5_5g_auto"), {}, 6);
  for (int i = 0; i < 2; ++i) ether.add_station(centred(), {{60.0 * i, 0, 40}, {}});
  const auto ways = from_fastest(ether.profile(), centred(), 60, 0);
  ASSERT_GE(ways.size(), 3u);
  for (size_t k = 1; k < ways.size(); ++k) EXPECT_LT(ways[k].bit_rate_mbps, ways[k - 1].bit_rate_mbps);
  EXPECT_EQ(from_fastest(ether.profile(), centred(), 1e5, 0).front().bit_rate_mbps, 6);
  // Sent so quietly that the fastest rate often fails and the slowest nearly never.
  std::vector<Profile> quiet{ways.front(), ways.back()};
  for (auto& p : quiet) p.tx_power_dbm = 2;
  const auto got = [&](const std::vector<Profile>& how, bool stream, double from) {
    ether.tune_stream(0, how), ether.tune(0, how.front());
    int n = 0;
    double late = 0;
    for (int k = 0; k < 1000; ++k) {
      const double t = from + 0.003 * k;
      ether.move(1, {{140 + 0.01 * k, 0, 40}, {}});
      if (stream) ether.send_stream(0, 1, k, 1000, t);
      else ether.send(0, k, 1000, t);
      if (k % 50 == 0) ether.send(0, 5000 + k, 63, t + 0.0001);
      for (const auto& d : ether.advance(t + 0.003)) n += d.packet < 5000, late = d.packet >= 5000 ? std::max(late, d.time - t) : late;
    }
    EXPECT_LT(late, 0.006);
    return n / 1000.0;
  };
  const double once = got(quiet, false, 0), repeated = got(quiet, true, 10);
  EXPECT_LT(once, 0.9);
  EXPECT_GT(repeated, 0.98);
}

TEST(Radio, SameSeedSameResult) {
  double last = -1;
  for (int run = 0; run < 2; ++run) {
    Ether ether(find_profile("esp32c5_1m"), {}, 9);
    for (int i = 0; i < 20; ++i) ether.add_station({}, {{i * 60.0, 0, 20}, {}});
    const double loss = chatter(ether, 20, 5).loss;
    if (run) {
      EXPECT_EQ(loss, last);
    }
    last = loss;
  }
}

TEST(Rate, TheNearerTheListenerTheQuieterAndNeverWeakerThanNeeded) {
  const Profile p = find_profile("esp32c5_auto");
  const Antenna a = centred();
  Environment e = empty_space();
  e.extra_loss_db = 20;
  double last = 0;
  for (const double metres : {10.0, 20.0, 40.0, 80.0}) {
    const Profile q = quietest(p, a, metres, e.extra_loss_db);
    const double there = Link(q, e).budget(at(0, 0, 50), a, at(metres, 0, 50), a).power_dbm;
    EXPECT_GE(there, q.sensitivity_dbm + 11.5) << metres;  // with room for fading
    EXPECT_GE(q.tx_power_dbm, std::max(last, p.least_power_dbm)) << metres;
    EXPECT_LE(q.tx_power_dbm, p.power_dbm(a)) << metres;
    last = q.tx_power_dbm;
  }
  const Profile far = quietest(p, a, 5000, e.extra_loss_db);  // as far as it gets
  EXPECT_EQ(far.bit_rate_mbps, 6);
  EXPECT_NEAR(far.tx_power_dbm, p.power_dbm(a), 1e-9);
  EXPECT_EQ(quietest(find_profile("esp32c5_6m"), a, 20, 0).tx_power_dbm, find_profile("esp32c5_6m").tx_power_dbm);  // cannot choose
}

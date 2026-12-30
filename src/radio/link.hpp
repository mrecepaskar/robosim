// From the owner's project uav-swarm (src/radio_model), where it is tested against field data as well; docs/radio.md.
// One radio link: how strong a signal arrives, and what that means for a packet.
// World frame: x and y horizontal, z up, ground at z = 0. Body frame: x forward, y left, z up. Metres, dB, dBm.
#pragma once
#include <cmath>
#include <functional>
#include <string>
#include <vector>

namespace radio {

struct Vec3 {
  double x{0}, y{0}, z{0};
  Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
  Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
  Vec3 operator*(double k) const { return {x * k, y * k, z * k}; }
  double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
  Vec3 cross(const Vec3& o) const { return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x}; }
  double norm() const { return std::sqrt(dot(*this)); }
};

struct Quat {  // body to world
  double w{1}, x{0}, y{0}, z{0};
  Vec3 rotate(const Vec3& v) const {
    const Vec3 u{x, y, z}, t = u.cross(v) * 2.0;
    return v + t * w + u.cross(t);
  }
  Vec3 back(const Vec3& v) const { return Quat{w, -x, -y, -z}.rotate(v); }
};

inline double to_db(double ratio) { return 10.0 * std::log10(std::max(ratio, 1e-30)); }
inline double from_db(double db) { return std::pow(10.0, 0.1 * db); }

struct Antenna {
  bool dipole{true};           // half-wave dipole or sleeve antenna; false: the same in every direction
  double peak_dbi{2.15};
  double null_db{-20.0};       // how deep the hole along the rod really gets, relative to the peak
  double cross_polar_db{-18};  // what is left when the two antennas are at right angles
  Vec3 axis{0, 0, 1};          // the rod, in the body frame
  Vec3 position{0, 0, 0.10};   // in the body frame, above or below the airframe
};

enum class Access {
  Csma,  // listen before talk, like Wi-Fi without acknowledgements
  Tdma,  // every station has its own slot, clocks shared through GNSS
};

// A radio module with its settings. Numbers come from the data sheet unless a comment says otherwise.
struct Profile {
  std::string name;
  double frequency_mhz{2442}, bandwidth_mhz{20};
  double bit_rate_mbps{1};
  double tx_power_dbm{20};
  double eirp_limit_dbm{20};     // the law; the power is turned down when the antenna gain would exceed it
  double sensitivity_dbm{-98};   // for a packet of reference_bytes with reference_loss
  double reference_bytes{1024}, reference_loss{0.1};
  double noise_figure_db{6};     // assumption; only matters together with interference
  double capture_db{6};          // a packet survives a collision when it is this much stronger; assumption, typical for Wi-Fi
  double preamble_us{192};
  int overhead_bytes{0};         // all headers and checksums around the payload
  Access access{Access::Csma};
  double sense_dbm{-90};         // hears others above this and waits
  double slot_us{20}, gap_us{50};  // CSMA: back-off slot and the quiet time before it
  int contention_window{31};
  double sense_delay_us{15};     // two stations that start within this time do not notice each other
  double tdma_guard_us{200};
  int tdma_bytes{250};           // the longest payload, every slot has room for it
  double host_delay_ms{1}, host_jitter_ms{0.3};  // cable and drivers between computer and module, on either side; assumption
  int queue{8};                  // packets waiting in the module, the oldest goes first
  double duty_limit{1.0};        // share of time a station may legally transmit; only reported
  int relay_hops{0};             // how often others pass a packet on; 0: no mesh
  int relay_every{0};            // pass on only every so many-th packet of a writer; the sequence number tells everybody which.
                                 // 0: one more for every 25 members, so a small swarm passes on all and a large one leaves room
  int relay_enough{2};           // do not pass it on after hearing this many copies
  double relay_wait_ms{100};     // at most, by chance; short waits make relays collide that do not hear each other
  double relay_beyond_m{0};      // pass on only when a station we hear is farther than this from the writer, and
                                 // nearer to us. 0: always. The positions are in the packets, so a real module knows them.

  struct Rate {
    double mbps, sensitivity_dbm;
  };
  std::vector<Rate> rates;       // the module can choose for every packet, slowest first; empty: always bit_rate_mbps
  std::vector<Rate> stream_rates;  // for video, which must not take long but may get lost when somebody disturbs it
  double least_power_dbm{2};     // it cannot send more quietly

  double power_dbm(const Antenna& a) const { return std::min(tx_power_dbm, eirp_limit_dbm - a.peak_dbi); }
  double airtime(int payload_bytes) const { return preamble_us * 1e-6 + 8.0 * (payload_bytes + overhead_bytes) / (bit_rate_mbps * 1e6); }
};

// Rate and power for packets that should be heard `metres` away and disturb as few others as possible: a packet takes
// the channel from everybody in earshot for as long as it lasts. But who could spoil it has to be in earshot.
// `losses_db`: of cables and attenuators, all together. `margin_db`: for fading and tilted antennas.
Profile quietest(const Profile& p, const Antenna& a, double metres, double losses_db, double margin_db = 12);
// For a stream of long packets: the fastest rate that gets there with the given margin, then slower ones for packets that
// did not. All with full power: at this rate the packet is short, and one that has to be repeated disturbs more.
std::vector<Profile> from_fastest(const Profile& p, const Antenna& a, double metres, double losses_db, double margin_db = 12);

struct Interferer {  // a jammer, a Wi-Fi access point, a camera link
  Vec3 position;
  double eirp_dbm{20};  // within the receiver's bandwidth
};

struct Environment {
  double path_exponent{2.05};      // 2 is free space; between drones in the open 1.9 to 2.05 was measured
  double ground_permittivity{10};  // grass and soil, neither wet nor dry
  double ground_conductivity{0.02};
  double ground_roughness{0.03};   // m RMS, smears the reflection at steep angles
  bool ground{true};
  double rice_k_db{13};            // direct signal over scattered signal
  double shadow_db{2.0};           // slow variation, standard deviation
  double shadow_distance{20};      // m of movement until it is a different one
  double body_loss_db{10};         // through the airframe, battery and motors; 5 to 15 dB measured on quadcopters
  double extra_loss_db{0};         // cables, detuned antennas, cheap boards: unknown until measured, field tests suggest 10 dB and more
  double noise_rise_db{0};         // man-made noise over thermal noise, 10 dB and more in a town
  std::vector<Interferer> interferers;
  const std::vector<Interferer>* moving_interferers{nullptr};  // the same, kept up to date by the caller
  std::function<double(const Vec3&, const Vec3&)> ground_level;    // height of the ground between two places; 0 without it
  std::function<double(const Vec3&, const Vec3&)> obstruction_db;  // terrain and buildings, if the simulator knows them
};

struct Pose {
  Vec3 position;
  Quat attitude;
  bool airframe{true};  // false: a mast without a body around it
};

// The parts of one link that do not depend on chance.
struct Budget {
  double distance{0};
  double free_space_db{0};               // path loss alone, with extra_loss_db
  double tx_gain_dbi{0}, rx_gain_dbi{0};  // of the antennas in this direction, without the airframe
  double body_db{0};                     // lost in both airframes on the direct path
  double polarisation_db{0};             // <= 0
  double ground_db{0};                   // what the reflection adds or takes away
  double power_dbm{0};                   // received, without fading
};

class Link {
 public:
  Link(const Profile& p, const Environment& e);
  Budget budget(const Pose& tx, const Antenna& ta, const Pose& rx, const Antenna& ra) const;
  double noise_mw(const Pose& rx, const Antenna& ra) const;  // thermal noise, man-made noise and interferers
  // Loss probability. `own_mw`: other stations of the same kind that transmit at the same time.
  double packet_loss(double power_dbm, double noise_mw, double own_mw, int payload_bytes) const { return packet_loss_mw(from_db(power_dbm), noise_mw, own_mw, payload_bytes); }
  double packet_loss_mw(double power_mw, double noise_mw, double own_mw, int payload_bytes) const;
  double thermal_noise_dbm() const { return -174.0 + 10.0 * std::log10(profile_.bandwidth_mhz * 1e6) + profile_.noise_figure_db; }
  double wavelength() const { return 299.792458 / profile_.frequency_mhz; }

  const Profile& profile() const { return profile_; }

 private:
  Profile profile_;
  Environment env_;
  double quiet_mw_, own_weight_, steepness_;  // calculated once
};

double dipole_gain(const Antenna& a, double sin_angle);  // linear; angle between the rod and the direction

}  // namespace radio

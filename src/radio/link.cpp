#include "link.hpp"

#include <algorithm>
#include <complex>

namespace radio {
namespace {
constexpr double kPi = 3.14159265358979323846;
using Complex = std::complex<double>;

struct Field {  // what an antenna radiates in, or picks up from, one direction
  Vec3 direction;    // of the electric field, unit vector
  double amplitude;  // square root of the gain, airframe included
  double gain;       // of the antenna alone
  double body_db;
};

// `ray` is the direction of travel. `towards` is where the antenna looks: along the ray when sending, against it when receiving.
Field field(const Pose& pose, const Antenna& a, const Vec3& ray, const Vec3& towards, double body_loss_db) {
  const Vec3 rod = pose.attitude.rotate(a.axis);
  Vec3 e = rod - ray * rod.dot(ray);
  const double sine = e.norm();
  if (sine < 1e-6) {  // along the rod the direction is undefined: take the one closest to vertical
    const Vec3 up = std::abs(ray.z) < 0.99 ? Vec3{0, 0, 1} : Vec3{1, 0, 0};
    e = up - ray * up.dot(ray);
    e = e * (1.0 / e.norm());
  } else {
    e = e * (1.0 / sine);
  }
  Field f{e, 0, dipole_gain(a, sine), 0};
  if (pose.airframe) {  // the far side of the airframe is in its shadow, fading in over 35 degrees around the horizon
    const double side = a.position.z >= 0 ? 1.0 : -1.0;
    const double elevation = std::asin(std::clamp(side * pose.attitude.back(towards).z, -1.0, 1.0)) * 180.0 / kPi;
    const double u = std::clamp((5.0 - elevation) / 35.0, 0.0, 1.0);
    f.body_db = body_loss_db * u * u * (3 - 2 * u);
  }
  f.amplitude = std::sqrt(f.gain * from_db(-f.body_db));
  return f;
}
}  // namespace

double dipole_gain(const Antenna& a, double sine) {
  const double peak = from_db(a.peak_dbi);
  if (!a.dipole) return peak;
  sine = std::clamp(sine, 0.0, 1.0);
  const double cosine = std::sqrt(1 - sine * sine);
  const double pattern = sine < 1e-6 ? 0.0 : std::cos(0.5 * kPi * cosine) / sine;
  return peak * std::max(pattern * pattern, from_db(a.null_db));
}

namespace {
// Settings that get this far at one rate. The power may be more than allowed.
Profile at_rate(const Profile& p, const Profile::Rate& r, double loss, double margin_db) {
  Profile q = p;
  q.bit_rate_mbps = r.mbps, q.sensitivity_dbm = r.sensitivity_dbm;
  q.capture_db = p.capture_db + r.sensitivity_dbm - p.sensitivity_dbm;  // a faster packet needs a clearer signal
  // Who is near enough to spoil it at the listener has to notice it and wait. The listener may be on that side, and
  // several may talk at once far away: 5 dB for both, tried with grids of 1000 to 6000 stations.
  const double noticed = p.access == Access::Csma ? p.sense_dbm + q.capture_db + 5 + loss : p.least_power_dbm;
  q.tx_power_dbm = std::max({p.least_power_dbm, r.sensitivity_dbm + margin_db + loss, noticed});
  return q;
}
double loss_over(const Profile& p, const Antenna& a, double metres, double losses_db) {
  return 20 * std::log10(4 * kPi * std::max(metres, 1.0) * p.frequency_mhz / 299.792458) + losses_db - 2 * a.peak_dbi;
}
}  // namespace

Profile quietest(const Profile& p, const Antenna& a, double metres, double losses_db, double margin_db) {
  if (p.rates.empty()) return p;
  const double most = p.power_dbm(a), loss = loss_over(p, a, metres, losses_db);
  Profile best = p;
  double least = 1e300;
  for (const auto& r : p.rates) {
    Profile q = at_rate(p, r, loss, margin_db);
    if (q.tx_power_dbm > most && &r != &p.rates.front()) continue;
    q.tx_power_dbm = std::min(q.tx_power_dbm, most);
    const double disturbed = (q.airtime(90) + p.gap_us * 1e-6) * from_db(q.tx_power_dbm);  // about the area
    if (disturbed < least) least = disturbed, best = q;
  }
  return best;
}

std::vector<Profile> from_fastest(const Profile& p, const Antenna& a, double metres, double losses_db, double margin_db) {
  if (p.rates.empty()) return {p};
  const double most = p.power_dbm(a), loss = loss_over(p, a, metres, losses_db);
  std::vector<Profile> ways;
  for (const auto* rates : {&p.rates, &p.stream_rates})
    for (const auto& r : *rates) {
      Profile q = at_rate(p, r, loss, margin_db);
      if (q.tx_power_dbm > most && !ways.empty()) continue;
      q.tx_power_dbm = most, ways.insert(ways.begin(), q);
    }
  return ways;
}

Link::Link(const Profile& p, const Environment& e) : profile_(p), env_(e) {
  const double needed = profile_.sensitivity_dbm - thermal_noise_dbm();  // signal over noise for the reference loss
  quiet_mw_ = from_db(thermal_noise_dbm() + env_.noise_rise_db);
  own_weight_ = from_db(profile_.capture_db - needed);
  // Bit errors fall off exponentially with the signal, scaled so that the data sheet's point is met.
  const double reference = -std::expm1(std::log1p(-profile_.reference_loss) / (8 * profile_.reference_bytes));
  steepness_ = std::log(0.5 / reference) * from_db(-needed);
}

Budget Link::budget(const Pose& tx, const Antenna& ta, const Pose& rx, const Antenna& ra) const {
  Vec3 from = tx.position + tx.attitude.rotate(ta.position), to = rx.position + rx.attitude.rotate(ra.position);
  const Vec3 antennas[2] = {from, to};
  if (env_.ground_level) {
    const double level = env_.ground_level(from, to);
    from.z -= level, to.z -= level;
  }
  from.z = std::max(from.z, 0.02), to.z = std::max(to.z, 0.02);
  Budget b;
  b.distance = std::max((to - from).norm(), 0.1);
  const double lambda = wavelength(), k = 2 * kPi / lambda;
  const Vec3 ray = (to - from) * (1.0 / b.distance);
  const Field t = field(tx, ta, ray, ray, env_.body_loss_db), r = field(rx, ra, ray, ray * -1.0, env_.body_loss_db);
  const double match = t.direction.dot(r.direction);
  const Complex direct = t.amplitude * r.amplitude * match / b.distance * std::polar(1.0, -k * b.distance);

  Complex reflected = 0;
  if (env_.ground) {
    const Vec3 image{to.x, to.y, -to.z};
    const double length = (image - from).norm();
    const Vec3 down = (image - from) * (1.0 / length), up{down.x, down.y, -down.z};
    const double sine = -down.z, cosine2 = 1 - sine * sine;  // grazing angle
    const Complex eps(env_.ground_permittivity, -60.0 * env_.ground_conductivity * lambda);
    const Complex root = std::sqrt(eps - cosine2);
    const Complex vertical = (eps * sine - root) / (eps * sine + root), horizontal = (sine - root) / (sine + root);
    Vec3 h = down.cross({0, 0, 1});
    h = h.norm() < 1e-6 ? Vec3{1, 0, 0} : h * (1.0 / h.norm());
    const Field t2 = field(tx, ta, down, down, env_.body_loss_db), r2 = field(rx, ra, up, up * -1.0, env_.body_loss_db);
    const double smear = std::exp(-2.0 * std::pow(k * env_.ground_roughness * sine, 2));
    const Complex coupling = vertical * t2.direction.dot(h.cross(down)) * r2.direction.dot(h.cross(up)) +
                             horizontal * t2.direction.dot(h) * r2.direction.dot(h);
    reflected = coupling * smear * t2.amplitude * r2.amplitude / length * std::polar(1.0, -k * length);
  }
  const double leak = from_db(std::max(ta.cross_polar_db, ra.cross_polar_db)) * (1 - match * match) * std::pow(t.amplitude * r.amplitude / b.distance, 2);
  const double scale = std::pow(lambda / (4 * kPi), 2);
  b.free_space_db = -to_db(scale / (b.distance * b.distance)) + 10 * (env_.path_exponent - 2) * std::log10(std::max(b.distance, 1.0)) + env_.extra_loss_db;
  b.tx_gain_dbi = to_db(t.gain), b.rx_gain_dbi = to_db(r.gain), b.body_db = t.body_db + r.body_db;
  const double alone = std::norm(direct) + leak;
  b.polarisation_db = to_db(alone / std::pow(t.amplitude * r.amplitude / b.distance, 2));
  b.ground_db = to_db((std::norm(direct + reflected) + leak) / alone);
  b.power_dbm = profile_.power_dbm(ta) - b.free_space_db + b.tx_gain_dbi + b.rx_gain_dbi - b.body_db + b.polarisation_db + b.ground_db;
  if (env_.obstruction_db) b.power_dbm -= env_.obstruction_db(antennas[0], antennas[1]);
  return b;
}

double Link::noise_mw(const Pose& rx, const Antenna& ra) const {
  double sum = quiet_mw_;
  if (env_.interferers.empty() && !env_.moving_interferers) return sum;
  const Vec3 at = rx.position + rx.attitude.rotate(ra.position);
  const auto disturb = [&](const Interferer& i) {
    const double d = std::max((at - i.position).norm(), 0.5);
    const Vec3 ray = (at - i.position) * (1.0 / d);
    const Field f = field(rx, ra, ray, ray * -1.0, env_.body_loss_db);
    double loss = 20 * std::log10(4 * kPi * d / wavelength()) + 10 * (env_.path_exponent - 2) * std::log10(std::max(d, 1.0));
    if (env_.obstruction_db) loss += env_.obstruction_db(i.position, at);
    sum += from_db(i.eirp_dbm - loss) * f.amplitude * f.amplitude;
  };
  for (const auto& i : env_.interferers) disturb(i);
  if (env_.moving_interferers)
    for (const auto& i : *env_.moving_interferers) disturb(i);
  return sum;
}

double Link::packet_loss_mw(double power_mw, double noise_mw, double own_mw, int payload_bytes) const {
  const double exponent = steepness_ * power_mw / (noise_mw + own_mw * own_weight_);
  if (exponent > 40) return 0;
  return -std::expm1(8.0 * (payload_bytes + profile_.overhead_bytes) * std::log1p(-0.5 * std::exp(-exponent)));
}

}  // namespace radio

// Radio modules. Powers and sensitivities are data sheet values. Power limits are those of the Turkish
// short range device rules (BTK, March 2026) at 100 mW EIRP in 2.4 GHz with at most 10 mW per MHz.
#include "profiles.hpp"

#include <stdexcept>

namespace radio {
namespace {
Profile esp32c5(const std::string& name) {  // broadcast ESP-NOW frames: no acknowledgement, no access point
  Profile p;
  p.name = name;
  p.overhead_bytes = 43;  // 24 MAC header, 15 vendor header, 4 checksum
  return p;
}
}  // namespace

std::vector<Profile> profiles() {
  std::vector<Profile> all;

  Profile p = esp32c5("esp32c5_1m");  // the default rate, 802.11b with the long preamble
  p.tx_power_dbm = 20, p.sensitivity_dbm = -100.5, p.reference_loss = 0.08;
  all.push_back(p);

  p = esp32c5("esp32c5_6m");  // 802.11g
  p.bit_rate_mbps = 6, p.tx_power_dbm = 19, p.sensitivity_dbm = -95, p.reference_bytes = 1000;
  p.noise_figure_db = 4, p.preamble_us = 26, p.slot_us = 9, p.gap_us = 34, p.contention_window = 15, p.sense_delay_us = 4;
  p.sense_dbm = -88;
  all.push_back(p);

  // Chooses rate and power for every packet, by how far away it should be heard. 24 to 54 Mbit/s are left out: they need
  // a signal 14 to 23 dB above all others, so among many radios somebody far away spoils them.
  Profile q = p;
  q.name = "esp32c5_auto";
  q.rates = {{6, -95}, {9, -94}, {12, -93}, {18, -91}};  // data sheet, table 6-4
  q.stream_rates = {{24, -87}, {36, -84}};
  all.push_back(q);

  p.name = "esp32c5_5g_6m";  // 5170 to 5250 MHz, the only 5 GHz part that drones may use at 200 mW
  p.frequency_mhz = 5200, p.tx_power_dbm = 18, p.eirp_limit_dbm = 23, p.sensitivity_dbm = -94;
  all.push_back(p);

  q = p;
  q.name = "esp32c5_5g_auto";
  q.rates = {{6, -94}, {9, -93}, {12, -92}, {18, -90}};  // table 6-10
  q.stream_rates = {{24, -87}, {36, -83}};
  all.push_back(q);

  p = Profile{};  // 1 W module, turned down to 10 mW per MHz. Its two antennas are modelled as one, so diversity is missing.
  p.name = "microhard_pmddl2450";  // 8 MHz, BPSK 1/2; frame format and channel access are not published: assumed like Wi-Fi
  p.bandwidth_mhz = 8, p.bit_rate_mbps = 3, p.tx_power_dbm = 30, p.eirp_limit_dbm = 19, p.sensitivity_dbm = -99.5;
  p.noise_figure_db = 4, p.preamble_us = 100, p.overhead_bytes = 60, p.sense_dbm = -92;
  all.push_back(p);

  // The same chip with time slots instead of listening. Needs our own firmware.
  p = esp32c5("esp32c5_6m_tdma");
  p.bit_rate_mbps = 6, p.tx_power_dbm = 19, p.sensitivity_dbm = -95, p.reference_bytes = 1000;
  p.noise_figure_db = 4, p.preamble_us = 26, p.access = Access::Tdma;
  all.push_back(p);

  // SX1262 at 22 dBm for short orders over long ways: LoRa SF7, 250 kHz wide, 4/5 coded, in 869.4 to 869.65 MHz, where
  // 500 mW ERP are allowed for 10 % of the time. It does not listen first, so only one station may talk.
  p = Profile{};
  p.name = "sx1262_lora_sf7";
  p.frequency_mhz = 869.525, p.bandwidth_mhz = 0.25, p.bit_rate_mbps = 0.01094, p.tx_power_dbm = 22, p.eirp_limit_dbm = 29.1;
  p.sensitivity_dbm = -121.5, p.reference_bytes = 64, p.reference_loss = 0.01;  // calculated: noise figure 6 dB, signal 7.5 dB under the noise
  p.preamble_us = 6270, p.overhead_bytes = 10, p.duty_limit = 0.1;  // within 4 % of the data sheet's air time for 20 to 40 bytes
  all.push_back(p);

  // Telemetry modems of drones at their usual 64 kbit/s, which take turns: Holybro SiK V3 (docs.holybro.com) and RFD900x (RFDesign's data
  // sheet). Both give -105 dBm for one wrong bit in 100 000. Length of the turns and headers: assumed after the SiK firmware.
  p = Profile{};
  p.name = "sik_433", p.frequency_mhz = 433.9, p.bandwidth_mhz = 0.25, p.bit_rate_mbps = 0.064, p.tx_power_dbm = 20, p.eirp_limit_dbm = 30;
  p.sensitivity_dbm = -105, p.reference_bytes = 1024, p.reference_loss = 0.079, p.noise_figure_db = 6;
  p.preamble_us = 1200, p.overhead_bytes = 8, p.access = Access::Tdma, p.tdma_guard_us = 2000, p.tdma_bytes = 252, p.queue = 24;
  all.push_back(p);
  p.name = "sik_915", p.frequency_mhz = 915, p.bandwidth_mhz = 0.25;
  all.push_back(p);
  p.name = "rfd900x", p.tx_power_dbm = 30, p.eirp_limit_dbm = 36;
  all.push_back(p);

  // Remote control: ExpressLRS at 2.4 GHz, 250 packets a second (expresslrs.org, "Signal Health": -108 dBm). LoRa SF6, 800 kHz.
  p = Profile{};
  p.name = "elrs_24_250hz", p.frequency_mhz = 2440, p.bandwidth_mhz = 0.8, p.bit_rate_mbps = 0.05, p.tx_power_dbm = 20, p.eirp_limit_dbm = 20;
  p.sensitivity_dbm = -108, p.reference_bytes = 8, p.reference_loss = 0.1, p.preamble_us = 1300, p.access = Access::Tdma, p.tdma_guard_us = 100, p.tdma_bytes = 8;
  all.push_back(p);
  return all;
}

Profile find_profile(const std::string& name) {
  std::string known;
  for (const auto& p : profiles()) {
    if (p.name == name) return p;
    known += " " + p.name;
  }
  throw std::invalid_argument("unknown radio " + name + ", known:" + known);
}
}  // namespace radio

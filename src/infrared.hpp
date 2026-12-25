// How things look in infrared light: what they reflect of the sun and the sky, what they send out by being warm, and what
// the air between lets through. Radiances are in W/(m2 sr) within the band, temperatures in kelvin.
//
//   NIR   0.75 - 1.0 um   reflected light; plants are bright, water is dark, lamps for it are not seen by people
//   SWIR  0.9 - 1.7 um    reflected light; goes better through haze; snow and what is wet are dark
//   MWIR  3 - 5 um        heat, and some sun
//   LWIR  8 - 14 um       heat: the usual thermal camera
//   visible 0.4 - 0.7 um  what people see, in grey; for event cameras, and for day cameras without a graphics card
#pragma once

#include <array>
#include <string>
#include <vector>

#include "ray_sensors.hpp"

namespace robosim {

enum class Band { kNir, kSwir, kMwir, kLwir, kVisible };
Band BandNamed(const std::string &name);  // throws
const char *NameOf(Band band);
inline bool SeesHeat(Band band) { return band == Band::kMwir || band == Band::kLwir; }

/// What a black body sends out within a band.
class Glow {
 public:
  explicit Glow(Band band);
  double Radiance(double kelvin) const;
  double Kelvin(double radiance) const;

 private:
  std::vector<double> table_;  // one per kelvin
};
const Glow &GlowOf(Band band);

/// What a surface does, guessed from its colour as people see it.
struct Skin {
  double reflects = 0.3;   // in the band
  double absorbs = 0.7;    // of all the light of the sun
  double evaporates = 0;   // share of the heat of the sun that goes into water: plants, wet ground
};
Skin SkinOf(Band band, const std::array<float, 3> &colour, double metallic, double wet, double snow);

/// The world as a camera for one band meets it at one moment.
class Outdoors {
 public:
  Outdoors(Band band, const Air &air, double kelvin);  // kelvin: of the air at z = 0 when nobody has set it
  double AirAt(double z) const { return air_.kelvin > 0 ? air_.kelvin - air_.lapse * z : kelvin_; }
  /// Of a surface in balance: sun, cold sky and wind. `sun` is how much of it arrives (0 in the shade), `sky` how much of it is open.
  double Surface(const Skin &skin, const Vec3 &normal, double z, double sun, double sky) const;
  /// What comes from the open sky along a way that goes up.
  double Sky(const Vec3 &way) const;
  /// What a surface reflects of sun and sky.
  double Reflected(const Skin &skin, const Vec3 &normal, const Vec3 &way, double sun, double sky, double z) const;
  /// The share that comes through so many metres, and what the air adds.
  double Through(double range) const;
  double Haze() const { return haze_; }
  bool SunUp() const { return direct_ > 0; }
  const Vec3 &ToSun() const { return to_sun_; }
  double Extinction() const { return takes_; }

 private:
  Band band_;
  Air air_;
  double kelvin_;
  Vec3 to_sun_{0, 0, 1};
  double direct_ = 0, diffuse_ = 0;    // W/m2 of the whole sun, on a surface that faces it and on a level one
  double in_band_ = 0, sky_band_ = 0;  // the same within the band
  double takes_ = 0;                   // per metre
  double thick_ = 0;                   // of the clear sky upwards, in the band
  double back_ = 0;                    // W/m2 that the sky sends less than a black one as warm as the air
  double haze_ = 0;                    // light that the air itself sends, NIR and SWIR
};

}  // namespace robosim

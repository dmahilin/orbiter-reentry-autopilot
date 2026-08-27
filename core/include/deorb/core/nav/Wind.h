// Wind.
//
// Queried by position, not read off the vehicle. The distinction matters: the
// approach selection has to know the wind at the runway it is deciding whether
// to land on, which is somewhere the vehicle has not reached yet. A "current
// wind" reading cannot answer that.
//
// Orbiter 2024 has oapiGetWindVector and documents that it currently returns
// zero everywhere, with an explicit instruction not to rely on that. So the
// interface exists now, and the day an add-on supplies weather nothing in the
// guidance has to change.
//
// The adapter does NOT call it yet. This block used to say it did, which is the
// kind of claim that stops anyone looking: there is no adapter WindModel and no
// call to oapiGetWindVector anywhere in the project, so every approach flown so
// far has been flown in still air by construction rather than by measurement.
// The wiring is a small job and is owed; asserting it was done is not.
//
// Wind is the velocity of the air mass relative to the rotating surface. The
// vehicle's airspeed is therefore its ground velocity minus the wind, and that
// difference is the whole reason the two have to be carried separately:
// aerodynamics runs on airspeed, navigation runs on ground speed, and treating
// them as one quantity is correct only in still air.

#ifndef DEORB_CORE_NAV_WIND_H
#define DEORB_CORE_NAV_WIND_H

#include <vector>

#include "deorb/core/Vec3.h"

namespace deorb {
namespace nav {

// Wind in the local horizon frame at the query point.
struct Wind {
  double east = 0.0;   // [m/s]
  double north = 0.0;  // [m/s]
  double up = 0.0;     // [m/s], usually zero

  double speed() const;
  // Direction the wind blows towards, 0 = north, positive east [rad]. Note this
  // is the reverse of the meteorological convention, which names the direction
  // it comes from.
  double bearing() const;
};

class WindModel {
 public:
  virtual ~WindModel() = default;

  // Wind at a point. Must be safe to call for any position, including ones the
  // vehicle will never visit: the approach selection queries the runway ends
  // long before arriving.
  virtual Wind at(double lat, double lon, double altitude) const = 0;

  // Wind as a planet-fixed vector, for subtracting from a ground velocity.
  Vec3 vectorAt(double lat, double lon, double altitude) const;
};

// Still air. What Orbiter returns today, and the default everywhere.
class NoWind : public WindModel {
 public:
  Wind at(double lat, double lon, double altitude) const override;
};

// Wind that varies with altitude only, linearly interpolated between layers and
// held at the ends. Enough to give the harness something to fly against:
// the case that matters is a shear between the approach and the ground, and a
// headwind on one runway end that is a tailwind on the other.
class LayeredWind : public WindModel {
 public:
  struct Layer {
    double altitude = 0.0;  // [m]
    double east = 0.0;      // [m/s]
    double north = 0.0;     // [m/s]
  };

  // Layers are sorted by altitude on construction. An empty set is still air.
  explicit LayeredWind(std::vector<Layer> layers);

  // Convenience: a single wind of the given speed blowing from the given
  // bearing, constant with altitude. The bearing is the meteorological one,
  // the direction the wind comes from.
  static LayeredWind fromBearing(double speed, double fromBearing);

  Wind at(double lat, double lon, double altitude) const override;

 private:
  std::vector<Layer> layers_;
};

}  // namespace nav
}  // namespace deorb

#endif  // DEORB_CORE_NAV_WIND_H

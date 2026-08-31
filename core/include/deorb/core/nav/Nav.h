// Navigation and targeting.
//
// Shared by every guidance strategy: range and azimuth to the target, energy,
// and the geometry conversions between spherical coordinates and the
// planet-fixed cartesian frame. No control law lives here.

#ifndef DEORB_CORE_NAV_NAV_H
#define DEORB_CORE_NAV_NAV_H

#include "deorb/core/Types.h"

namespace deorb {
namespace nav {

struct NavSolution {
  double rangeToGo = 0.0;         // great-circle surface range to target [m]
  double azimuthToTarget = 0.0;   // initial great-circle bearing [rad]
  double azimuthError = 0.0;      // heading minus bearing, wrapped to +-pi [rad]
  double crossrange = 0.0;        // signed lateral offset from the great circle
                                  // through the vehicle along its heading [m];
                                  // positive means the target lies right
  double downrange = 0.0;         // along-track component of the range [m]
  double specificEnergy = 0.0;    // (v^2)/2 + g*h relative to the target [m^2 s^-2]
  double energyPerWeight = 0.0;   // specificEnergy / g, the TAEM E/W term [m]
  double altitudeRate = 0.0;      // [m/s]
  double timeToTarget = 0.0;      // rangeToGo / ground speed, zero below 1 m/s [s]
};

// Wraps an angle to (-pi, pi].
double wrapPi(double angle);

// Wraps an angle to [0, 2pi).
double wrapTwoPi(double angle);

// Great-circle distance over a sphere of the given radius.
double greatCircleRange(double lat1, double lon1, double lat2, double lon2, double radius);

// Initial bearing from point 1 to point 2, 0 = north, positive east.
double greatCircleBearing(double lat1, double lon1, double lat2, double lon2);

// The point reached by starting at lat1/lon1 and following a great circle on
// the given initial bearing for the given surface distance. The inverse of
// greatCircleRange and greatCircleBearing together, and the way to place an
// entry interface a stated distance up-range of a runway.
void destination(double lat1, double lon1, double bearing, double distance, double radius,
                 double &lat2, double &lon2);

// Planet-fixed cartesian position of a geocentric latitude/longitude/radius.
Vec3 sphericalToCartesian(double lat, double lon, double radius);

// Inverse of sphericalToCartesian. radius may be null.
void cartesianToSpherical(const Vec3 &p, double &lat, double &lon, double *radius);

// Converts a planet-fixed velocity into the local horizon quantities the
// guidance uses. Zero-speed input yields zero fpa and heading rather than NaN.
void velocityToFlightPath(double lat, double lon, const Vec3 &velocity,
                          double &speed, double &fpa, double &heading);

// Local gravitational acceleration at radius r.
double gravity(const PlanetModel &planet, double radius);

// Signed distance from a point to an ORIENTED great circle: the one through
// (lineLat, lineLon) leaving it on course lineBearing.
//
// Positive means the point lies to the LEFT of that course, which is the same
// as saying the line lies to the RIGHT of the point - the sense NavSolution
// already uses for crossrange, where positive means the target is to the right.
// So a lateral law can read either quantity and steer the same way.
//
// This is a different question from NavSolution::crossrange, which measures the
// target against the vehicle's OWN heading and therefore moves whenever the
// vehicle turns. The line here is fixed by the plan, so the distance to it is a
// position error and a controller can close it.
double crossTrackToLine(double lat, double lon, double lineLat, double lineLon,
                        double lineBearing, double radius);

// The osculating perigee and apogee of the orbit the vehicle is on right now,
// as altitudes above the mean radius.
//
// This is the pair that says whether an entry is CAPTURED. A perigee inside the
// atmosphere is not enough on its own: if the pass removes too little energy
// before perigee, the apogee after it is still outside and the vehicle skips
// back out. Both numbers together are the condition, and neither alone is.
//
// Computed from the INERTIAL velocity - the ground velocity plus the surface
// rotation - because an osculating orbit is an inertial object. Using the
// ground speed puts the perigee hundreds of kilometres underground and hides
// exactly the case this exists to show.
void osculatingOrbit(const VehicleState &state, const PlanetModel &planet,
                     double &perigeeAltitude, double &apogeeAltitude);

NavSolution solve(const VehicleState &state, const Target &target, const PlanetModel &planet);

}  // namespace nav
}  // namespace deorb

#endif  // DEORB_CORE_NAV_NAV_H

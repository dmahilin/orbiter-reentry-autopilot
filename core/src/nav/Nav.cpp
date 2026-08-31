#include "deorb/core/nav/Nav.h"

#include <algorithm>
#include <cmath>

namespace deorb {
namespace nav {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

// Below this speed the flight path angle and heading carry no information, and
// the naive formulas would divide by zero during rollout and at wheel stop.
constexpr double kMinSpeed = 1e-3;

struct HorizonFrame {
  Vec3 up;
  Vec3 east;
  Vec3 north;
};

HorizonFrame horizonFrame(double lat, double lon) {
  const double cl = std::cos(lat);
  const double sl = std::sin(lat);
  const double co = std::cos(lon);
  const double so = std::sin(lon);
  HorizonFrame f;
  f.up = {cl * co, cl * so, sl};
  f.east = {-so, co, 0.0};
  f.north = cross(f.up, f.east);
  return f;
}

}  // namespace

double wrapPi(double angle) {
  double a = std::fmod(angle + kPi, kTwoPi);
  if (a <= 0.0) a += kTwoPi;
  return a - kPi;
}

double wrapTwoPi(double angle) {
  double a = std::fmod(angle, kTwoPi);
  if (a < 0.0) a += kTwoPi;
  return a;
}

double greatCircleRange(double lat1, double lon1, double lat2, double lon2, double radius) {
  // Haversine rather than the spherical law of cosines: the latter loses all
  // precision at the short ranges that matter on final approach.
  const double dlat = lat2 - lat1;
  const double dlon = lon2 - lon1;
  const double sdlat = std::sin(0.5 * dlat);
  const double sdlon = std::sin(0.5 * dlon);
  const double a = sdlat * sdlat + std::cos(lat1) * std::cos(lat2) * sdlon * sdlon;
  return 2.0 * radius * std::asin(std::sqrt(std::min(1.0, a)));
}

double greatCircleBearing(double lat1, double lon1, double lat2, double lon2) {
  const double dlon = lon2 - lon1;
  const double y = std::sin(dlon) * std::cos(lat2);
  const double x = std::cos(lat1) * std::sin(lat2) - std::sin(lat1) * std::cos(lat2) * std::cos(dlon);
  if (y == 0.0 && x == 0.0) return 0.0;
  return std::atan2(y, x);
}

void destination(double lat1, double lon1, double bearing, double distance, double radius,
                 double &lat2, double &lon2) {
  if (radius <= 0.0) {
    lat2 = lat1;
    lon2 = lon1;
    return;
  }
  const double delta = distance / radius;  // angular distance
  const double sinLat1 = std::sin(lat1);
  const double cosLat1 = std::cos(lat1);
  const double sinDelta = std::sin(delta);
  const double cosDelta = std::cos(delta);

  const double sinLat2 =
      std::clamp(sinLat1 * cosDelta + cosLat1 * sinDelta * std::cos(bearing), -1.0, 1.0);
  lat2 = std::asin(sinLat2);
  lon2 = lon1 + std::atan2(std::sin(bearing) * sinDelta * cosLat1,
                           cosDelta - sinLat1 * sinLat2);
  lon2 = wrapPi(lon2);
}

Vec3 sphericalToCartesian(double lat, double lon, double radius) {
  const double cl = std::cos(lat);
  return {radius * cl * std::cos(lon), radius * cl * std::sin(lon), radius * std::sin(lat)};
}

void cartesianToSpherical(const Vec3 &p, double &lat, double &lon, double *radius) {
  const double r = norm(p);
  if (radius) *radius = r;
  if (r <= 0.0) {
    lat = 0.0;
    lon = 0.0;
    return;
  }
  lat = std::asin(std::clamp(p.z / r, -1.0, 1.0));
  lon = std::atan2(p.y, p.x);
}

void velocityToFlightPath(double lat, double lon, const Vec3 &velocity,
                          double &speed, double &fpa, double &heading) {
  const HorizonFrame f = horizonFrame(lat, lon);
  speed = norm(velocity);
  if (speed < kMinSpeed) {
    speed = 0.0;
    fpa = 0.0;
    heading = 0.0;
    return;
  }
  const double vUp = dot(velocity, f.up);
  const double vEast = dot(velocity, f.east);
  const double vNorth = dot(velocity, f.north);
  fpa = std::asin(std::clamp(vUp / speed, -1.0, 1.0));
  heading = std::atan2(vEast, vNorth);
}

double gravity(const PlanetModel &planet, double radius) {
  if (radius <= 0.0) return 0.0;
  return planet.mu / (radius * radius);
}

double crossTrackToLine(double lat, double lon, double lineLat, double lineLon,
                        double lineBearing, double radius) {
  if (radius <= 0.0) return 0.0;

  // The great circle is the plane through the centre containing the line's
  // start and its initial track direction; its unit normal names the plane.
  // The sine of the angular distance from any point to the circle is the
  // point's component along that normal, which is exact at every range rather
  // than only for small offsets.
  const HorizonFrame f = horizonFrame(lineLat, lineLon);
  const Vec3 track = f.north * std::cos(lineBearing) + f.east * std::sin(lineBearing);
  const Vec3 normal = unit(cross(f.up, track));

  const Vec3 point = sphericalToCartesian(lat, lon, 1.0);
  return radius * std::asin(std::clamp(dot(point, normal), -1.0, 1.0));
}

void osculatingOrbit(const VehicleState &state, const PlanetModel &planet,
                     double &perigeeAltitude, double &apogeeAltitude) {
  perigeeAltitude = 0.0;
  apogeeAltitude = 0.0;
  const double r = state.radius > 0.0 ? state.radius : planet.meanRadius + state.altitude;
  if (!(r > 0.0) || !(planet.mu > 0.0)) return;

  // Ground velocity to inertial: add the velocity of the surface under it.
  const HorizonFrame f = horizonFrame(state.lat, state.lon);
  const Vec3 inertial = state.groundVelocity + f.east * (planet.rotationRate * r *
                                                         std::cos(state.lat));
  const double v = norm(inertial);
  if (!(v > 0.0)) return;

  const double energy = 0.5 * v * v - planet.mu / r;
  if (energy >= 0.0) return;  // escaping; there is no apogee to report

  const double a = -planet.mu / (2.0 * energy);
  const Vec3 position = state.position.x != 0.0 || state.position.y != 0.0
                            ? state.position
                            : sphericalToCartesian(state.lat, state.lon, r);
  const double h = norm(cross(position, inertial));
  const double e = std::sqrt(std::max(
      0.0, 1.0 + 2.0 * energy * h * h / (planet.mu * planet.mu)));

  perigeeAltitude = a * (1.0 - e) - planet.meanRadius;
  apogeeAltitude = a * (1.0 + e) - planet.meanRadius;
}

NavSolution solve(const VehicleState &state, const Target &target, const PlanetModel &planet) {
  NavSolution s;

  s.altitudeRate = state.groundSpeed * std::sin(state.fpa);

  // Energy is referenced to the runway, so it reaches zero at touchdown at
  // zero speed. g is evaluated once at the target to keep the reference fixed.
  const double gTarget = gravity(planet, planet.meanRadius + target.elevation);
  const double heightAboveTarget = state.altitude - target.elevation;
  s.specificEnergy = 0.5 * state.groundSpeed * state.groundSpeed + gTarget * heightAboveTarget;
  s.energyPerWeight = gTarget > 0.0 ? s.specificEnergy / gTarget : 0.0;

  if (!target.valid) return s;

  // Range is measured over the sphere at the target radius: using the vehicle
  // radius would overstate the range by the altitude ratio, which is 6 % at
  // entry interface.
  const double rangeRadius = planet.meanRadius + target.elevation;
  s.rangeToGo = greatCircleRange(state.lat, state.lon, target.lat, target.lon, rangeRadius);
  s.azimuthToTarget = greatCircleBearing(state.lat, state.lon, target.lat, target.lon);
  s.azimuthError = wrapPi(state.heading - s.azimuthToTarget);

  // Decompose the range about the current ground track. Positive crossrange
  // means the target lies to the right of where the vehicle is pointing.
  const double delta = rangeRadius > 0.0 ? s.rangeToGo / rangeRadius : 0.0;
  const double dtheta = wrapPi(s.azimuthToTarget - state.heading);
  s.crossrange = rangeRadius * std::asin(std::clamp(std::sin(delta) * std::sin(dtheta), -1.0, 1.0));
  s.downrange = rangeRadius * std::atan2(std::sin(delta) * std::cos(dtheta), std::cos(delta));

  s.timeToTarget = state.groundSpeed > 1.0 ? s.rangeToGo / state.groundSpeed : 0.0;
  return s;
}

}  // namespace nav
}  // namespace deorb

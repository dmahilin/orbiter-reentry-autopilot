#include <cmath>

#include "TestFramework.h"
#include "deorb/core/nav/Nav.h"
#include "deorb/core/nav/Wind.h"

using namespace deorb;

namespace {

constexpr double kPi = 3.14159265358979323846;

// Earth as Orbiter models it. Values come from Config/Earth.cfg and are checked
// against the simulator by the adapter at run time rather than assumed here.
PlanetModel earth() {
  PlanetModel p;
  p.meanRadius = 6371000.0;
  p.mu = 3.986004418e14;
  p.rotationRate = 7.292115e-5;
  return p;
}

}  // namespace

TEST(WrapPiKeepsAnglesInRange) {
  CHECK_NEAR(nav::wrapPi(0.0), 0.0, 1e-12);
  CHECK_NEAR(nav::wrapPi(kPi), kPi, 1e-12);
  CHECK_NEAR(nav::wrapPi(-kPi), kPi, 1e-12);
  CHECK_NEAR(nav::wrapPi(3.0 * kPi), kPi, 1e-12);
  CHECK_NEAR(nav::wrapPi(1.5 * kPi), -0.5 * kPi, 1e-12);
  CHECK_NEAR(nav::wrapPi(-1.5 * kPi), 0.5 * kPi, 1e-12);
}

TEST(WrapTwoPiKeepsAnglesInRange) {
  CHECK_NEAR(nav::wrapTwoPi(-0.25 * kPi), 1.75 * kPi, 1e-12);
  CHECK_NEAR(nav::wrapTwoPi(2.25 * kPi), 0.25 * kPi, 1e-12);
}

TEST(GreatCircleRangeMatchesKnownArcs) {
  const double r = 6371000.0;
  CHECK_NEAR(nav::greatCircleRange(0.0, 0.0, 0.0, 0.0, r), 0.0, 1e-9);
  CHECK_NEAR(nav::greatCircleRange(0.0, 0.0, 0.0, 0.5 * kPi, r), 0.5 * kPi * r, 1e-6);
  CHECK_NEAR(nav::greatCircleRange(-0.5 * kPi, 0.0, 0.5 * kPi, 0.0, r), kPi * r, 1e-6);

  // One degree of latitude is one sixtieth of the polar circumference.
  CHECK_NEAR(nav::greatCircleRange(0.0, 0.0, kPi / 180.0, 0.0, r), r * kPi / 180.0, 1e-6);
}

TEST(GreatCircleBearingPointsTheRightWay) {
  CHECK_NEAR(nav::greatCircleBearing(0.0, 0.0, 0.1, 0.0), 0.0, 1e-12);          // north
  CHECK_NEAR(nav::greatCircleBearing(0.0, 0.0, 0.0, 0.1), 0.5 * kPi, 1e-12);    // east
  CHECK_NEAR(nav::greatCircleBearing(0.0, 0.0, -0.1, 0.0), kPi, 1e-12);         // south
  CHECK_NEAR(nav::greatCircleBearing(0.0, 0.0, 0.0, -0.1), -0.5 * kPi, 1e-12);  // west
}

TEST(SphericalCartesianRoundTrip) {
  const double lat = 0.4;
  const double lon = -1.2;
  const double radius = 6500000.0;
  const Vec3 p = nav::sphericalToCartesian(lat, lon, radius);
  double lat2 = 0.0, lon2 = 0.0, r2 = 0.0;
  nav::cartesianToSpherical(p, lat2, lon2, &r2);
  CHECK_NEAR(lat2, lat, 1e-12);
  CHECK_NEAR(lon2, lon, 1e-12);
  CHECK_NEAR(r2, radius, 1e-6);
}

TEST(VelocityToFlightPathHandlesCardinalDirections) {
  const double lat = 0.0;
  const double lon = 0.0;
  double speed = 0.0, fpa = 0.0, heading = 0.0;

  // Straight up at the equator on the prime meridian is +x in the planet frame.
  nav::velocityToFlightPath(lat, lon, Vec3{100.0, 0.0, 0.0}, speed, fpa, heading);
  CHECK_NEAR(speed, 100.0, 1e-9);
  CHECK_NEAR(fpa, 0.5 * kPi, 1e-9);

  // Due east is +y there.
  nav::velocityToFlightPath(lat, lon, Vec3{0.0, 100.0, 0.0}, speed, fpa, heading);
  CHECK_NEAR(fpa, 0.0, 1e-9);
  CHECK_NEAR(heading, 0.5 * kPi, 1e-9);

  // Due north is +z there.
  nav::velocityToFlightPath(lat, lon, Vec3{0.0, 0.0, 100.0}, speed, fpa, heading);
  CHECK_NEAR(fpa, 0.0, 1e-9);
  CHECK_NEAR(heading, 0.0, 1e-9);
}

TEST(VelocityToFlightPathIsFiniteAtRest) {
  double speed = 1.0, fpa = 1.0, heading = 1.0;
  nav::velocityToFlightPath(0.3, 0.3, Vec3{}, speed, fpa, heading);
  CHECK_NEAR(speed, 0.0, 0.0);
  CHECK_NEAR(fpa, 0.0, 0.0);
  CHECK_NEAR(heading, 0.0, 0.0);
}

TEST(CrossrangeIsPositiveWhenTargetLiesRight) {
  const PlanetModel planet = earth();

  VehicleState state;
  state.lat = 0.0;
  state.lon = 0.0;
  state.altitude = 0.0;
  state.radius = planet.meanRadius;
  state.groundSpeed = 2000.0;
  state.heading = 0.0;  // due north

  Target target;
  target.valid = true;
  target.lat = 0.0;
  target.lon = 0.01;  // due east, so to the right of a northbound track

  const nav::NavSolution s = nav::solve(state, target, planet);
  CHECK(s.crossrange > 0.0);
  CHECK_NEAR(s.crossrange, s.rangeToGo, 1.0);
  CHECK_NEAR(s.downrange, 0.0, 1.0);
  CHECK_NEAR(s.azimuthError, -0.5 * kPi, 1e-9);

  // Mirror the target to the west and the sign must flip.
  target.lon = -0.01;
  const nav::NavSolution west = nav::solve(state, target, planet);
  CHECK(west.crossrange < 0.0);
}

TEST(DownrangeIsTheWholeRangeWhenPointedAtTheTarget) {
  const PlanetModel planet = earth();

  VehicleState state;
  state.lat = 0.0;
  state.lon = 0.0;
  state.radius = planet.meanRadius;
  state.groundSpeed = 2000.0;
  state.heading = 0.0;

  Target target;
  target.valid = true;
  target.lat = 0.05;
  target.lon = 0.0;

  const nav::NavSolution s = nav::solve(state, target, planet);
  CHECK_NEAR(s.downrange, s.rangeToGo, 1e-6);
  CHECK_NEAR(s.crossrange, 0.0, 1e-6);
  CHECK_NEAR(s.azimuthError, 0.0, 1e-12);
}

TEST(EnergyIsZeroAtRestOnTheRunway) {
  const PlanetModel planet = earth();

  Target target;
  target.valid = true;
  target.lat = 0.5;
  target.lon = 0.5;
  target.elevation = 100.0;

  VehicleState state;
  state.lat = target.lat;
  state.lon = target.lon;
  state.altitude = target.elevation;
  state.radius = planet.meanRadius + target.elevation;
  state.groundSpeed = 0.0;

  const nav::NavSolution s = nav::solve(state, target, planet);
  CHECK_NEAR(s.specificEnergy, 0.0, 1e-9);
  CHECK_NEAR(s.energyPerWeight, 0.0, 1e-9);
  CHECK_NEAR(s.rangeToGo, 0.0, 1e-6);
}

TEST(EnergyPerWeightEqualsHeightPlusVelocityHead) {
  const PlanetModel planet = earth();

  Target target;
  target.valid = true;
  target.lat = 0.0;
  target.lon = 0.0;
  target.elevation = 0.0;

  VehicleState state;
  state.lat = 0.0;
  state.lon = 0.0;
  state.altitude = 30000.0;
  state.radius = planet.meanRadius + state.altitude;
  state.groundSpeed = 900.0;

  const double g = nav::gravity(planet, planet.meanRadius);
  const nav::NavSolution s = nav::solve(state, target, planet);
  CHECK_NEAR(s.energyPerWeight, 30000.0 + 0.5 * 900.0 * 900.0 / g, 1e-6);
}

TEST(DestinationInvertsRangeAndBearing) {
  const double r = 6371000.0;
  const double lat1 = 0.5;
  const double lon1 = -1.4;

  // Go somewhere, then measure the way back: the range and the bearing must be
  // the ones that were asked for. This is the function that places an entry
  // interface a stated distance up-range of a runway, so an error here moves
  // every test entry.
  for (double bearing = -3.0; bearing < 3.0; bearing += 0.7) {
    for (double distance : {1000.0, 500000.0, 4000000.0}) {
      double lat2 = 0.0, lon2 = 0.0;
      nav::destination(lat1, lon1, bearing, distance, r, lat2, lon2);
      CHECK_NEAR(nav::greatCircleRange(lat1, lon1, lat2, lon2, r), distance, 1.0);
      CHECK_NEAR(nav::wrapPi(nav::greatCircleBearing(lat1, lon1, lat2, lon2) - bearing),
                 0.0, 1e-9);
    }
  }
}

TEST(DestinationHandlesCardinalDirections) {
  const double r = 6371000.0;
  const double quarter = 0.5 * kPi * r;

  // Due north from the equator by a quarter circumference is the pole.
  double lat = 0.0, lon = 0.0;
  nav::destination(0.0, 0.0, 0.0, quarter, r, lat, lon);
  CHECK_NEAR(lat, 0.5 * kPi, 1e-9);

  // Due east along the equator by a quarter circumference is 90 degrees of
  // longitude, and stays on the equator.
  nav::destination(0.0, 0.0, 0.5 * kPi, quarter, r, lat, lon);
  CHECK_NEAR(lat, 0.0, 1e-9);
  CHECK_NEAR(lon, 0.5 * kPi, 1e-9);

  // Zero distance is a no-op rather than a NaN.
  nav::destination(0.3, 0.4, 1.0, 0.0, r, lat, lon);
  CHECK_NEAR(lat, 0.3, 1e-12);
  CHECK_NEAR(lon, 0.4, 1e-12);
}

TEST(WindSeparatesAirspeedFromGroundSpeed) {
  // The whole reason the two velocities are carried separately. A vehicle
  // flying north over the ground into a northerly wind has an airspeed higher
  // than its ground speed by the wind, and every aerodynamic quantity follows
  // the airspeed while every navigation quantity follows the ground speed.
  const nav::LayeredWind wind = nav::LayeredWind::fromBearing(30.0, 0.0);  // from the north

  const nav::Wind w = wind.at(0.5, 0.5, 1000.0);
  CHECK_NEAR(w.speed(), 30.0, 1e-9);
  CHECK_NEAR(w.north, -30.0, 1e-9);  // blowing towards the south
  CHECK_NEAR(w.east, 0.0, 1e-9);

  // As a planet-fixed vector at the equator on the prime meridian, south is -z.
  const Vec3 v = wind.vectorAt(0.0, 0.0, 0.0);
  CHECK_NEAR(v.z, -30.0, 1e-9);
}

TEST(StillAirIsTheDefaultAndCostsNothing) {
  const nav::NoWind still;
  const nav::Wind w = still.at(1.0, 2.0, 50000.0);
  CHECK_NEAR(w.speed(), 0.0, 0.0);

  const Vec3 v = still.vectorAt(1.0, 2.0, 50000.0);
  CHECK_NEAR(norm(v), 0.0, 0.0);
}

TEST(LayeredWindInterpolatesAndHoldsAtTheEnds) {
  // A shear between the approach and the ground is the case the terminal phase
  // has to survive, so the harness needs to be able to describe one.
  const nav::LayeredWind wind({{0.0, 5.0, 0.0}, {1000.0, 25.0, 0.0}});

  CHECK_NEAR(wind.at(0.0, 0.0, 0.0).east, 5.0, 1e-9);
  CHECK_NEAR(wind.at(0.0, 0.0, 500.0).east, 15.0, 1e-9);
  CHECK_NEAR(wind.at(0.0, 0.0, 1000.0).east, 25.0, 1e-9);

  // Outside the layers the ends hold rather than extrapolating.
  CHECK_NEAR(wind.at(0.0, 0.0, -100.0).east, 5.0, 1e-9);
  CHECK_NEAR(wind.at(0.0, 0.0, 40000.0).east, 25.0, 1e-9);
}

TEST(CrossTrackToLineIsPositiveToTheLeft) {
  const double r = earth().meanRadius;

  // A line leaving the origin due north. A point to the WEST of it is to the
  // left of that course, which the sign convention calls positive.
  const double west = nav::crossTrackToLine(0.0, -0.01, 0.0, 0.0, 0.0, r);
  CHECK(west > 0.0);
  const double east = nav::crossTrackToLine(0.0, 0.01, 0.0, 0.0, 0.0, r);
  CHECK(east < 0.0);

  // Antisymmetric about the line, and equal in magnitude for mirrored points.
  CHECK_NEAR(west, -east, 1e-6);

  // Magnitude: a point one hundredth of a radian off a meridian sits that
  // angle times the radius away from it, and greatCircleRange agrees.
  const double expected = nav::greatCircleRange(0.0, 0.0, 0.0, 0.01, r);
  CHECK_NEAR(std::fabs(east), expected, 1.0);

  // On the line itself, at the start and far along it, the distance is zero.
  CHECK_NEAR(nav::crossTrackToLine(0.0, 0.0, 0.0, 0.0, 0.0, r), 0.0, 1e-6);
  CHECK_NEAR(nav::crossTrackToLine(0.4, 0.0, 0.0, 0.0, 0.0, r), 0.0, 1e-6);
}

TEST(CrossTrackToLineFollowsTheCourseNotThePoints) {
  const double r = earth().meanRadius;

  // Reversing the course reverses the sign: the same point is now on the other
  // hand of the same circle.
  const double north = nav::crossTrackToLine(0.0, -0.01, 0.0, 0.0, 0.0, r);
  const double south = nav::crossTrackToLine(0.0, -0.01, 0.0, 0.0, kPi, r);
  CHECK_NEAR(north, -south, 1e-6);

  // A line on a slant, checked against a point placed by destination() one
  // hundred kilometres to its left: ninety degrees anticlockwise of the course.
  const double bearing = 1.0;  // [rad]
  double lat = 0.0, lon = 0.0;
  nav::destination(0.2, 0.3, nav::wrapTwoPi(bearing - 0.5 * kPi), 100000.0, r, lat, lon);
  CHECK_NEAR(nav::crossTrackToLine(lat, lon, 0.2, 0.3, bearing, r), 100000.0, 5.0);
}

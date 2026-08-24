#include <cmath>

#include "TestFramework.h"
#include "deorb/core/nav/Kepler.h"

using namespace deorb;
using namespace deorb::nav;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kMu = 3.986004418e14;
constexpr double kRadius = 6371000.0;

PlanetModel rotatingEarth() {
  PlanetModel p;
  p.meanRadius = kRadius;
  p.mu = kMu;
  p.rotationRate = 7.292115e-5;
  return p;
}

// A circular orbit at the given altitude, in the equatorial plane.
StateVector circularOrbit(double altitude) {
  const double r = kRadius + altitude;
  StateVector s;
  s.position = {r, 0.0, 0.0};
  s.velocity = {0.0, std::sqrt(kMu / r), 0.0};
  return s;
}

}  // namespace

TEST(CircularOrbitHasZeroEccentricityAndTheRightPeriod) {
  const StateVector s = circularOrbit(300000.0);
  const OrbitalElements el = elementsFromState(s, kMu);
  CHECK(el.valid);
  CHECK_NEAR(el.eccentricity, 0.0, 1e-9);
  CHECK_NEAR(el.semiMajorAxis, kRadius + 300000.0, 1e-3);
  CHECK_NEAR(el.inclination, 0.0, 1e-9);

  const double a = el.semiMajorAxis;
  CHECK_NEAR(el.period, 2.0 * kPi * std::sqrt(a * a * a / kMu), 1e-6);
}

TEST(EllipticElementsRoundTripThroughState) {
  StateVector s;
  s.position = {6800000.0, 1200000.0, 900000.0};
  s.velocity = {-1200.0, 6900.0, 2100.0};

  const OrbitalElements el = elementsFromState(s, kMu);
  CHECK(el.valid);
  const StateVector back = stateFromElements(el, kMu);

  CHECK_NEAR(back.position.x, s.position.x, 1e-3);
  CHECK_NEAR(back.position.y, s.position.y, 1e-3);
  CHECK_NEAR(back.position.z, s.position.z, 1e-3);
  CHECK_NEAR(back.velocity.x, s.velocity.x, 1e-6);
  CHECK_NEAR(back.velocity.y, s.velocity.y, 1e-6);
  CHECK_NEAR(back.velocity.z, s.velocity.z, 1e-6);
}

TEST(PropagatingAFullPeriodReturnsToTheStart) {
  const StateVector s = circularOrbit(400000.0);
  const OrbitalElements el = elementsFromState(s, kMu);
  const StateVector after = propagate(s, kMu, el.period);

  CHECK_NEAR(after.position.x, s.position.x, 1.0);
  CHECK_NEAR(after.position.y, s.position.y, 1.0);
  CHECK_NEAR(after.position.z, s.position.z, 1.0);
}

TEST(PropagationConservesEnergyAndAngularMomentum) {
  StateVector s;
  s.position = {6900000.0, 0.0, 0.0};
  s.velocity = {0.0, 8200.0, 1500.0};  // eccentric and inclined

  const double energy0 = 0.5 * dot(s.velocity, s.velocity) - kMu / norm(s.position);
  const double h0 = norm(cross(s.position, s.velocity));

  const StateVector after = propagate(s, kMu, 1234.0);
  const double energy1 = 0.5 * dot(after.velocity, after.velocity) - kMu / norm(after.position);
  const double h1 = norm(cross(after.position, after.velocity));

  CHECK_NEAR(energy1 / energy0, 1.0, 1e-9);
  CHECK_NEAR(h1 / h0, 1.0, 1e-9);
}

TEST(DescendingRadiusCrossingIsAfterApoapsis) {
  // Apoapsis 400 km, periapsis 50 km: a decayed orbit that reaches the entry
  // interface, which is exactly the geometry deorbit targeting produces.
  const double ra = kRadius + 400000.0;
  const double rp = kRadius + 50000.0;
  OrbitalElements el;
  el.semiMajorAxis = 0.5 * (ra + rp);
  el.eccentricity = (ra - rp) / (ra + rp);
  el.valid = true;

  const double entryRadius = kRadius + 120000.0;
  double nu = 0.0;
  CHECK(trueAnomalyAtRadius(el, entryRadius, true, nu));
  CHECK(nu > kPi);  // past apoapsis, on the way down
  CHECK_NEAR(radiusAtTrueAnomaly(el, nu), entryRadius, 1e-3);

  double nuUp = 0.0;
  CHECK(trueAnomalyAtRadius(el, entryRadius, false, nuUp));
  CHECK(nuUp < kPi);
  CHECK_NEAR(radiusAtTrueAnomaly(el, nuUp), entryRadius, 1e-3);
}

TEST(OrbitThatNeverReachesTheRadiusReportsFailure) {
  const StateVector s = circularOrbit(400000.0);
  OrbitalElements el = elementsFromState(s, kMu);
  // Force a small eccentricity so the function does not reject it as circular.
  el.eccentricity = 1e-4;
  double nu = 0.0;
  CHECK(!trueAnomalyAtRadius(el, kRadius + 120000.0, true, nu));
}

TEST(TimeOfFlightOverHalfAnOrbitIsHalfThePeriod) {
  StateVector s;
  s.position = {7000000.0, 0.0, 0.0};
  s.velocity = {0.0, 8000.0, 0.0};
  const OrbitalElements el = elementsFromState(s, kMu);
  CHECK(el.valid);

  const double half = timeOfFlight(el, 0.0, kPi, kMu);
  CHECK_NEAR(half, 0.5 * el.period, 1e-6);

  const double full = timeOfFlight(el, 0.3, 0.3, kMu);
  CHECK_NEAR(full, 0.0, 1e-6);
}

TEST(FixedToInertialRoundTrips) {
  const PlanetModel planet = rotatingEarth();
  StateVector fixed;
  fixed.position = {6800000.0, 300000.0, 1200000.0};
  fixed.velocity = {100.0, 7500.0, -200.0};

  const double elapsed = 900.0;
  const StateVector inertial = toInertial(fixed, planet, elapsed);
  const StateVector back = toFixed(inertial, planet, elapsed);

  CHECK_NEAR(back.position.x, fixed.position.x, 1e-6);
  CHECK_NEAR(back.position.y, fixed.position.y, 1e-6);
  CHECK_NEAR(back.position.z, fixed.position.z, 1e-6);
  CHECK_NEAR(back.velocity.x, fixed.velocity.x, 1e-9);
  CHECK_NEAR(back.velocity.y, fixed.velocity.y, 1e-9);
  CHECK_NEAR(back.velocity.z, fixed.velocity.z, 1e-9);
}

TEST(GroundTrackDriftsWestBecauseThePlanetTurnsUnderIt) {
  // A point standing still in inertial space appears to move west in the
  // rotating frame. Getting this backwards would put every landing site on the
  // wrong side of the ground track.
  const PlanetModel planet = rotatingEarth();
  StateVector inertial;
  inertial.position = {kRadius + 120000.0, 0.0, 0.0};
  inertial.velocity = {0.0, 0.0, 0.0};

  const double elapsed = 600.0;  // 10 minutes
  const StateVector fixed = toFixed(inertial, planet, elapsed);

  const double longitude = std::atan2(fixed.position.y, fixed.position.x);
  CHECK_NEAR(longitude, -planet.rotationRate * elapsed, 1e-12);
  CHECK(longitude < 0.0);
}

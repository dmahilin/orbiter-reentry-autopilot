// The deorbit burn.
//
// These are not accuracy tests. They are tests that the solver answers the
// question it was asked: a burn that puts the vehicle at the entry interface
// inside the window the entry guidance published, with the planet having turned
// underneath by the right amount while it coasted.
//
// The last of those is the one worth having. A solver that forgets the planet
// rotates produces an answer that looks perfect and misses by the distance the
// runway travelled during the coast, which at this latitude is several hundred
// kilometres.

#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>

#include "TestFramework.h"
#include "deorb/core/deorbit/DeorbitSolver.h"
#include "deorb/core/nav/Kepler.h"
#include "deorb/core/nav/Nav.h"

using namespace deorb;
using namespace deorb::deorbit;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr double kRadius = 6371000.0;

PlanetModel earth() {
  PlanetModel p;
  p.meanRadius = kRadius;
  p.mu = 3.986004418e14;
  p.rotationRate = 7.292115e-5;
  p.surfaceDensity = 1.225;
  p.scaleHeight = 8500.0;
  p.speedOfSoundSL = 340.0;
  return p;
}

// A circular orbit passing over a stated point on a stated heading.
//
// Built this way rather than from elements with a chosen node, because a burn
// solution only exists if the ground track goes somewhere near the runway, and
// an arbitrary right ascension almost never does. Starting from a point the
// vehicle is actually over makes the fixture state the geometry it means
// instead of hoping for it.
nav::StateVector circularOrbitOver(double lat, double lon, double altitude, double heading) {
  const PlanetModel planet = earth();
  const double radius = kRadius + altitude;

  nav::StateVector fixed;
  fixed.position = nav::sphericalToCartesian(lat, lon, radius);

  // Horizontal, at the speed a circular orbit needs. The speed is inertial, so
  // the planet-fixed velocity has the surface motion taken back out of it.
  const double cl = std::cos(lat), sl = std::sin(lat);
  const double co = std::cos(lon), so = std::sin(lon);
  const Vec3 up{cl * co, cl * so, sl};
  const Vec3 east{-so, co, 0.0};
  const Vec3 north = cross(up, east);
  const double speed = std::sqrt(planet.mu / radius);
  const Vec3 inertialVelocity =
      north * (speed * std::cos(heading)) + east * (speed * std::sin(heading));

  nav::StateVector inertial;
  inertial.position = fixed.position;
  inertial.velocity = inertialVelocity;
  return nav::toFixed(inertial, planet, 0.0);
}

// The distance back along the ground track at which a deorbit is possible at
// all, which is not the same distance as the range the entry has to fly.
//
// This fixture used to start 4100 km short of the runway, which is the range
// the acceptance window asks for AT THE INTERFACE. It is the wrong place to
// ignite. Leaving a 300 km orbit and falling to 100 km takes most of a
// revolution, and the vehicle covers the better part of ten thousand
// kilometres of ground doing it, so from 4100 km out there is no burn that
// arrives at the interface with the runway still ahead. The old search
// reported a solution anyway, by taking the crossing that lands beyond the
// runway, and the range from a point past the runway back to it reads exactly
// like the range to a runway still to come.
constexpr double kIgnitionStandoff = 16000000.0;

// The vehicle on a great circle towards the Shuttle Landing Facility, far
// enough out that the descent fits between here and the interface.
nav::StateVector approachingOrbit(double altitude) {
  const double tlat = 28.6156 * kDeg, tlon = -80.6944 * kDeg;

  // Walk back along the great circle that arrives on a south easterly heading.
  const double bearing = (115.0 + 180.0) * kDeg;
  double lat = 0.0, lon = 0.0;
  nav::destination(tlat, tlon, bearing, kIgnitionStandoff, kRadius, lat, lon);

  const double heading = nav::greatCircleBearing(lat, lon, tlat, tlon);
  return circularOrbitOver(lat, lon, altitude, heading);
}

Problem shuttleLandingFacility() {
  Problem p;
  p.planet = earth();
  p.target.valid = true;
  p.target.lat = 28.6156 * kDeg;
  p.target.lon = -80.6944 * kDeg;
  p.target.heading = 330.1 * kDeg;
  p.entryAltitude = 100000.0;

  // The acceptance window. In flight these come from DragProfile::footprint;
  // here they are stated directly so the test is about the solver and not about
  // the profile.
  p.desiredRange = 4100000.0;
  p.minRange = 3400000.0;
  p.maxRange = 5200000.0;
  p.maxCrossrange = 900000.0;

  p.maxDeltaV = 400.0;
  return p;
}

}  // namespace

TEST(DeorbitFindsABurnThatReachesTheAcceptanceWindow) {
  const Problem problem = shuttleLandingFacility();
  const nav::StateVector state = approachingOrbit(300000.0);

  const Solution s = solve(state, problem);
  CHECK(s.valid);
  CHECK(s.deltaV > 0.0);
  CHECK(s.deltaV <= problem.maxDeltaV);
  CHECK(s.entryRange >= problem.minRange);
  CHECK(s.entryRange <= problem.maxRange);
  CHECK(s.timeToEntry > s.timeToIgnition);
}

TEST(DeorbitBurnIsRetrogradeAndLowersThePerigee) {
  const Problem problem = shuttleLandingFacility();
  const nav::StateVector state = approachingOrbit(300000.0);
  const Solution s = solve(state, problem);
  CHECK(s.valid);

  // The vehicle must actually be descending when it gets there. A solution with
  // a positive flight path angle has found the ascending crossing, which is the
  // same radius and the wrong side of the orbit entirely.
  CHECK(s.entryFpa < 0.0);

  // And it must arrive slower than it started, which is what a retrograde burn
  // followed by a fall to a lower altitude produces on this orbit.
  CHECK(s.entrySpeed > 0.0);
  CHECK(s.entrySpeed < 8500.0);
}

TEST(TheRangeIsNotMonotoneInTheBurn) {
  const Problem problem = shuttleLandingFacility();
  const nav::StateVector state = approachingOrbit(300000.0);

  // The velocity search used to be a plain bisection, which is only legitimate
  // on a monotone residual. It is not monotone: sweeping the burn at one
  // ignition point traces a V, because a small burn descends so late that the
  // vehicle overflies the runway before reaching the interface, and the range
  // measured back to the runway from beyond it is large. This asserts the V is
  // really there, so that if the shape ever changes the search is revisited
  // rather than quietly going back to being wrong.
  double smallest = 1.0e30;
  double atStart = 0.0, atEnd = 0.0;
  bool haveStart = false;
  for (double dv = 20.0; dv < 400.0; dv += 5.0) {
    const Solution at = evaluate(state, problem, 600.0, dv);
    if (!at.valid) continue;
    if (!haveStart) {
      atStart = at.entryRange;
      haveStart = true;
    }
    atEnd = at.entryRange;
    if (at.entryRange < smallest) smallest = at.entryRange;
  }
  CHECK(haveStart);
  CHECK(smallest < atStart);
  CHECK(smallest < atEnd);
}

TEST(TheSolverNeverAimsAtARunwayItHasAlreadyPassed) {
  const Problem problem = shuttleLandingFacility();
  const nav::StateVector state = approachingOrbit(300000.0);
  const Solution s = solve(state, problem);
  CHECK(s.valid);

  // A great-circle range is a distance and carries no direction, so the only
  // thing separating an interface crossing short of the runway from one beyond
  // it is this flag. Without it the search picks the near arm of the V, which
  // needs a smaller burn and is therefore what any search that only looks at
  // range will find first.
  CHECK(s.siteAhead);
}

TEST(AFullTankIsNotABracket) {
  Problem problem = shuttleLandingFacility();
  const nav::StateVector state = approachingOrbit(300000.0);

  // A DeltaGlider's main engines carry tens of kilometres per second and the
  // burn needs tens of metres per second. The search used to take the budget as
  // the upper end of its bracket, evaluate a burn that leaves no descending
  // ellipse at all, and fail at every ignition point in the revolution. The
  // answer must not depend on how full the tank happens to be.
  problem.maxDeltaV = 400.0;
  const Solution small = solve(state, problem);
  problem.maxDeltaV = 25000.0;
  const Solution large = solve(state, problem);

  CHECK(small.valid);
  CHECK(large.valid);
  CHECK_NEAR(small.deltaV, large.deltaV, 1.0);
}

TEST(TheSolverAccountsForThePlanetTurningDuringTheCoast) {
  Problem problem = shuttleLandingFacility();
  const nav::StateVector state = approachingOrbit(300000.0);
  const Solution s = solve(state, problem);
  if (!s.valid) std::printf("  [solve failed: %s]\n", s.failure);
  CHECK(s.valid);

  // Recompute the range the solver reported, from its own entry point to the
  // target, and check it agrees. That only holds if the entry point was
  // expressed in the frame the runway is in at the time of arrival.
  const double range = nav::greatCircleRange(s.entryLat, s.entryLon, problem.target.lat,
                                             problem.target.lon, kRadius);
  CHECK_NEAR(range, s.entryRange, 1.0);

  // The coast is long enough for the rotation to matter: at this latitude the
  // surface moves about 350 m/s, so a coast of even a few hundred seconds moves
  // the runway by more than the tolerance any range test would use.
  const double surfaceSpeed =
      earth().rotationRate * kRadius * std::cos(problem.target.lat);
  CHECK(s.timeToEntry * surfaceSpeed > 100000.0);
}

TEST(DeorbitReportsFailureRatherThanGuessingWhenItCannotReach) {
  Problem problem = shuttleLandingFacility();
  problem.maxDeltaV = 1.0;  // nothing like enough to leave a 300 km orbit

  const nav::StateVector state = approachingOrbit(300000.0);
  const Solution s = solve(state, problem);
  CHECK(!s.valid);
  CHECK(s.failure != nullptr);
  CHECK(std::string(s.failure).size() > 0);
}

TEST(AFiniteBurnIgnitesEarlierThanTheImpulseItStandsFor) {
  Problem problem = shuttleLandingFacility();
  const nav::StateVector state = approachingOrbit(300000.0);

  const Solution impulsive = evaluate(state, problem, 600.0, 120.0);
  if (!impulsive.valid) std::printf("  [evaluate failed: %s]\n", impulsive.failure);
  problem.burnAcceleration = 2.0;  // m/s^2
  const Solution finite = evaluate(state, problem, 600.0, 120.0);

  CHECK(impulsive.valid);
  CHECK(finite.valid);
  CHECK_NEAR(finite.burnDuration, 60.0, 1e-9);

  // Half the burn duration earlier, so the midpoint of the real burn sits where
  // the impulse was assumed to be.
  CHECK_NEAR(finite.timeToIgnition, impulsive.timeToIgnition - 30.0, 1e-9);
}

// The capture corridor, pinned to the one flown pass there is.
//
// SLF deorbit, 2026-08-31: the range-targeting law burned to a perigee of
// 88.3 km from a 400.2 km apogee, and the pass removed 6.09e5 J/kg - measured
// from the apogee drop, 400190 m to 138182 m - against the 6.5e5 capture needs.
// The vehicle skipped back out and aerobraked for another revolution. The
// project owner flew it and landed three thousand kilometres past the Cape.

namespace {

Problem corridorProblem() {
  Problem p = shuttleLandingFacility();
  // The window the FLIGHT publishes, not the narrow one the range-law fixture
  // uses. The corridor law fixes the burn's depth, so the interface range comes
  // from ignition phasing alone; a window tuned for a law that could steepen
  // the descent at will is unreachable by phasing from the fixture's orbit, and
  // the first version of this test failed on exactly that.
  p.minRange = 6.011e6;
  p.maxRange = 19.77e6;
  p.maxCrossrange = 2.295e6;
  // The DeltaGlider at its entry attitude, hypersonic: CD 0.2481, CL 0.4571
  // from the shipped table at 40 degrees, S = 90 m^2, m = 12212 kg.
  p.dragAreaOverMass = 90.0 * 0.2481 / 12212.0;
  p.aeroAreaOverMass = 90.0 * std::sqrt(0.2481 * 0.2481 + 0.4571 * 0.4571) / 12212.0;
  p.maxLoadFactor = 3.0;
  p.entryAltitude = 99000.0;

  // The corridor question needs the real air. The exponential fit is wrong by
  // factors up the entry, and the pass integral lives exactly there.
  std::ifstream atm(DEORB_EARTH_ATMOSPHERE);
  std::string error;
  CHECK(loadAtmosphere(atm, p.planet, error));
  return p;
}

}  // namespace

TEST(ThePassModelBracketsTheFlownPass) {
  const Problem p = corridorProblem();

  // The measured energy of the flown pass, from its own apogee drop.
  const double rp = kRadius + 88300.0;
  const double measured = p.planet.mu / (rp + kRadius + 138182.0) -
                          p.planet.mu / (rp + kRadius + 400190.0);
  CHECK_NEAR(measured, 6.09e5, 0.05e5);

  // The model reads HIGH by construction - the arc does not decelerate - and
  // the flown ratio was 1.42. Pin it inside [1.0, 1.7]: below one it would call
  // real skips captures, above 1.7 the margin of two stops covering it.
  const double model = passEnergyRemoved(
      p.planet, rp, kRadius + 400190.0, p.dragAreaOverMass);
  CHECK(model > measured);
  CHECK(model < 1.7 * measured);
}

TEST(TheCorridorCallsTheFlownSkipASkip) {
  const Problem p = corridorProblem();
  const Corridor c = captureCorridor(p, kRadius + 400190.0);

  CHECK(c.valid);
  // The flown 88.3 km perigee skipped, so the capture wall must be DEEPER.
  CHECK(c.captureAlt < 88300.0);
  // And the walls must be ordered with real room between them.
  CHECK(c.captureAlt - c.loadAlt > 5000.0);
  // The load wall must be where the arc's own peak load crosses three g, which
  // the prototype put near 62 km; give it the model's honest slack.
  CHECK(c.loadAlt > 50000.0);
  CHECK(c.loadAlt < 70000.0);
}

TEST(TheSolverBurnsToTheCorridorMiddleAndSaysSo) {
  const Problem p = corridorProblem();
  // The scenario's own state: the 400 km orbit the SLF deorbit starts from.
  const nav::StateVector state =
      circularOrbitOver(-34.4239 * kDeg, 91.962 * kDeg, 400000.0, 76.0 * kDeg);

  const Solution s = solve(state, p);
  CHECK(s.valid);
  CHECK(s.siteAhead);
  CHECK(s.corridorCaptureAlt > 0.0);
  CHECK(s.corridorLoadAlt > 0.0);

  // The middle, and it was MEASURED against the shallow quarter: middle landed
  // -104 km/-10.7 km, shallow quarter -2074 km/+786 km, because a shallow pass
  // grazes thin air for longer and loses control where the dive loses energy.
  const double wanted = 0.5 * (s.corridorCaptureAlt + s.corridorLoadAlt);
  CHECK_NEAR(s.perigeeAltitude, wanted, 2000.0);

  // And the pass it predicts removes at least the margin times the need.
  CHECK(s.passEnergyModel >= 2.0 * s.passEnergyNeeded * 0.99);
}

TEST(AnEmptyCorridorRefusesTheBurnByName) {
  Problem p = corridorProblem();
  // An airframe that may not take even a tenth of a g cannot capture at all:
  // the load wall climbs above the capture wall and the corridor closes.
  p.maxLoadFactor = 0.02;
  const nav::StateVector state = approachingOrbit(300000.0);

  const Solution s = solve(state, p);
  CHECK(!s.valid);
  CHECK(std::string(s.failure).find("corridor") != std::string::npos);
}

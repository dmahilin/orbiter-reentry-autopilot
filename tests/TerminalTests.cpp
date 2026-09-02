// Does the terminal phase actually capture the runway?
//
// Every other test in this suite checks a formula. These fly the lateral
// channel: a kinematic model turns at the commanded bank and nothing else
// moves, so a sign error in the alignment geometry shows up as a vehicle that
// circles the wrong way instead of as a number that is slightly off.
//
// Speed and altitude are held fixed on purpose. The vertical channel and the
// energy loops are not under test here, and letting them run would mean a
// failure could come from anywhere.

#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>

#include "TestFramework.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/core/nav/Nav.h"
#include "deorb/core/terminal/TaemTerminal.h"

using namespace deorb;
using namespace deorb::terminal;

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

bool shippedProfile(VehicleProfile &profile) {
  std::ifstream in(DEORB_DELTAGLIDER_PROFILE);
  if (!in) return false;
  std::string error;
  return loadVehicleProfile(in, profile, error);
}

Target northRunway() {
  Target t;
  t.valid = true;
  t.lat = 0.0;
  t.lon = 0.0;
  t.elevation = 0.0;
  t.heading = 0.0;  // landing due north
  t.length = 4000.0;
  t.width = 100.0;
  return t;
}

// Position in the runway frame: x along the landing direction, negative on
// approach; y to the right of it. The same frame TaemTerminal works in, written
// out again here so a test failure cannot be explained away by the code under
// test also being the code that measures the answer.
struct Frame {
  double x = 0.0;
  double y = 0.0;
};

Frame frameOf(const VehicleState &s, const Target &t) {
  const double range = nav::greatCircleRange(s.lat, s.lon, t.lat, t.lon, kRadius);
  const double bearing = nav::greatCircleBearing(s.lat, s.lon, t.lat, t.lon);
  const double fromThreshold = nav::wrapPi(bearing + kPi - t.heading);
  return {range * std::cos(fromThreshold), range * std::sin(fromThreshold)};
}

// Place a vehicle at a point in that frame.
VehicleState placeAt(const Target &t, double x, double y, double altitude, double speed,
                     double heading) {
  // From the threshold, x along the runway heading and y at right angles to it.
  double lat = t.lat, lon = t.lon;
  if (x != 0.0) {
    nav::destination(lat, lon, x >= 0.0 ? t.heading : t.heading + kPi, std::fabs(x), kRadius,
                     lat, lon);
  }
  if (y != 0.0) {
    nav::destination(lat, lon, t.heading + (y >= 0.0 ? 0.5 * kPi : -0.5 * kPi), std::fabs(y),
                     kRadius, lat, lon);
  }

  VehicleState s;
  s.lat = lat;
  s.lon = lon;
  s.altitude = altitude;
  s.radius = kRadius + altitude;
  s.groundSpeed = speed;
  s.airspeed = speed;
  s.heading = heading;
  s.mass = 15470.0;
  s.mach = speed / 340.0;
  s.density = 1.225 * std::exp(-altitude / 8500.0);
  s.dynPressure = 0.5 * s.density * speed * speed;
  s.fpa = 0.0;
  return s;
}

// Coordinated turn at the commanded bank, everything else frozen.
//
// Positive bank banks to starboard, so the ground track turns right and the
// compass heading increases. That convention is set by the 3-DOF model, where
// the lift is tilted along cross(forward, up), and it is the convention the
// guidance has to agree with.
void advance(VehicleState &s, double bank, double dt) {
  const double g = 9.81;
  const double turnRate = g * std::tan(bank) / std::max(s.groundSpeed, 1.0);
  s.heading = nav::wrapTwoPi(s.heading + turnRate * dt);
  double lat = s.lat, lon = s.lon;
  nav::destination(s.lat, s.lon, s.heading, s.groundSpeed * dt, kRadius, lat, lon);
  s.lat = lat;
  s.lon = lon;
  s.time += dt;
}

struct FlightResult {
  bool reachedTurn = false;
  bool reachedPrefinal = false;
  double finalLateral = 0.0;
  double finalAlong = 0.0;
  double finalHeadingError = 0.0;
  double maxLateralAfterTurn = 0.0;
};

// Fly the lateral channel from a starting offset and report where it ends up.
FlightResult flyLateral(double startX, double startY, double startHeading, double seconds) {
  FlightResult result;

  VehicleProfile profile;
  if (!shippedProfile(profile)) return result;

  TaemTerminal terminal;
  std::string error;
  if (!terminal.configure(profile, earth(), error)) return result;

  const Target target = northRunway();
  const double speed = profile.approachSpeed;

  // Start on the reference energy, so the run is not diverted into an S-turn by
  // an energy excess that has nothing to do with what is being tested. The
  // reference is only known after one update, so probe first and then reset.
  VehicleState probe = placeAt(target, startX, startY, 10000.0, speed, startHeading);
  nav::NavSolution nav = nav::solve(probe, target, earth());
  terminal.reset(probe, nav, target);
  terminal.update(probe, nav, target, 0.1);
  const double referenceEnergy = terminal.terminalState().referenceEnergy;
  const double altitude = referenceEnergy - speed * speed / (2.0 * 9.81);

  VehicleState state = placeAt(target, startX, startY, std::max(altitude, 500.0), speed,
                               startHeading);
  nav = nav::solve(state, target, earth());
  terminal.reset(state, nav, target);

  const double dt = 0.5;
  for (double t = 0.0; t < seconds; t += dt) {
    nav = nav::solve(state, target, earth());
    const Command command = terminal.update(state, nav, target, dt);

    // Ride the reference energy exactly. Holding a fixed altitude instead would
    // turn into a growing energy excess as the range comes down, and the run
    // would be diverted into an S-turn by a fault that is not the one under
    // test.
    const double wanted =
        terminal.terminalState().referenceEnergy - speed * speed / (2.0 * 9.81);
    state.altitude = std::max(wanted, 200.0);
    state.radius = kRadius + state.altitude;
    state.density = 1.225 * std::exp(-state.altitude / 8500.0);
    state.dynPressure = 0.5 * state.density * speed * speed;

    if (terminal.leg() == TaemTerminal::Leg::Prefinal) result.reachedPrefinal = true;
    if (result.reachedTurn) {
      result.maxLateralAfterTurn =
          std::max(result.maxLateralAfterTurn, std::fabs(frameOf(state, target).y));
    }
    advance(state, command.bank, dt);

    // Held level and at speed by construction, so the only thing that can end
    // the run early is arriving.
    const Frame frame = frameOf(state, target);
    if (frame.x > 0.0 && std::fabs(frame.y) < 2000.0) break;
  }

  const Frame frame = frameOf(state, target);
  result.finalLateral = frame.y;
  result.finalAlong = frame.x;
  result.finalHeadingError = nav::wrapPi(state.heading - target.heading);
  return result;
}

}  // namespace

// The one the picture showed: approaching from behind and to the right, the
// vehicle should join the alignment circle turning the same way the circle is
// flown, not head on into it.
// The four alignment tests that stood here are gone with the machinery they
// tested.
//
// They exercised the HacTurn leg - capture from the right, from the left,
// arriving crosswise, and holding the circle - and that leg was deleted on
// 2026-09-01 when the route took the horizontal path. What they were checking
// is now checked where it lives: plan::RouteBuilder builds the turn and
// terminal::RouteTracker flies it, and both have their own tests, including
// the case that killed the old machinery - a vehicle already lined up being
// sent round a full circle.
//
// Deleted rather than adapted, because a test that no longer has a subject is
// not a weaker test, it is a false one.


TEST(TheVerticalChannelNeverAsksForAPathSteeperThanTheApproach) {
  VehicleProfile profile;
  CHECK(shippedProfile(profile));

  TaemTerminal terminal;
  std::string error;
  CHECK(terminal.configure(profile, earth(), error));

  const Target target = northRunway();

  // Arriving at the terminal interface as the flight did: high, fast, and with
  // far more energy than the approach can hold.
  VehicleState state = placeAt(target, -110000.0, 20000.0, 35000.0, 1040.0, target.heading);
  nav::NavSolution nav = nav::solve(state, target, earth());
  terminal.reset(state, nav, target);

  double steepestPath = 0.0;
  for (int i = 0; i < 400; ++i) {
    nav = nav::solve(state, target, earth());
    const Command command = terminal.update(state, nav, target, 0.1);
    if (!command.valid) break;
    // What the commanded vertical acceleration would settle the path at.
    const double sink = -command.aoa;  // placeholder, replaced below
    (void)sink;
    steepestPath = std::max(steepestPath, std::fabs(terminal.diagnostics().referenceAltitudeRate) /
                                              std::max(state.groundSpeed, 1.0));
  }
  steepestPath = std::atan(steepestPath);

  // The invariant is NOT best glide. Best glide is minimum drag, and pinning a
  // vehicle that is long on energy to minimum drag is what floated one over the
  // runway on 2026-08-25 - at 8 km and 145 m/s that attitude carried 128.6 kN
  // of lift against 119.7 kN of weight, so it could not descend at all.
  //
  // The invariant is that the vehicle is never asked to unload its wing and
  // dive out of the sky. Flown steeply is fine; flown ballistically is not.
  CHECK(steepestPath < 21.0 * kPi / 180.0);
}

// The vertical loop bandwidth is derived, so it has to land where the
// derivation says it does. The Shuttle's own entry guidance ran this loop
// between 0.054 and 0.179 rad/s and that is the sanity band.
//
// It sat at 0.858 rad/s for the whole life of the file, ten times too fast,
// because it was sized against a flare height that was declared and never
// assigned. Six places read that zero and none of them noticed.
TEST(TheVerticalLoopBandwidthLandsInTheShuttleBand) {
  VehicleProfile profile;
  CHECK(shippedProfile(profile));

  TaemTerminal terminal;
  std::string error;
  CHECK(terminal.configure(profile, earth(), error));

  const double wn = terminal.verticalFrequency();
  CHECK(wn > 0.054);
  CHECK(wn < 0.179);
}

// The reference energy, split into height and speed.
//
// The channel used to assume all the energy bar a fixed head of
// approachSpeed^2/2g was height, which at 125 km of range asserted the vehicle
// should be at 44.7 km doing 180 m/s - 486 Pa, a fifth of this vehicle's own
// stall floor. Adding the dynamic pressure closes the system: h and V are no
// longer free, and the height that comes out is 24.7 km rather than 44.7.
//
// Measured on 2026-08-25, this is worth twenty kilometres and it changes the
// SIGN of the altitude error at the terminal handover, from thirteen kilometres
// low to six kilometres high. Six high is what the vehicle actually was: its
// speedbrake sat fully out for the whole of the terminal phase.
TEST(TheSplitReferenceAgreesWithTheGlideSlopeWhereItIsCaptured) {
  VehicleProfile profile;
  CHECK(shippedProfile(profile));

  TaemTerminal terminal;
  std::string error;
  CHECK(terminal.configure(profile, earth(), error));

  const HacGeometry hac = terminal.hacGeometry();

  // At the rollout point the two references must be the same path, or capturing
  // the glide slope is a step and not a capture.
  const double atRollout = terminal.referenceSplitAltitude(hac.finalDistance);
  const double slopeAtRollout = terminal.referenceAltitude(hac.finalDistance);
  CHECK(slopeAtRollout > 1000.0);
  CHECK(std::fabs(atRollout - slopeAtRollout) < 0.10 * slopeAtRollout);

  // And far out they must not be, because that is the whole defect: the glide
  // slope extended backwards asks for an altitude nothing can arrive at.
  const double farRange = 125000.0;
  const double splitFar = terminal.referenceSplitAltitude(farRange);
  const double slopeFar = terminal.referenceAltitude(farRange);
  CHECK(slopeFar > 40000.0);
  CHECK(splitFar < 30000.0);
  CHECK(slopeFar - splitFar > 10000.0);

  // The split must be self consistent: a vehicle at that height and speed is at
  // the reference dynamic pressure, which is the equation that produced it.
  const double v = terminal.referenceSplitSpeed(farRange);
  const double rho = terminal.referenceDensity(splitFar);
  const double q = 0.5 * rho * v * v;
  CHECK_NEAR(q, terminal.referenceDynPressure(), 0.01 * terminal.referenceDynPressure());

  // And it must descend. A reference that rises with decreasing range is not a
  // reference, it is a wall.
  CHECK(terminal.referenceSplitAltitude(60000.0) < splitFar);
  CHECK(terminal.referenceSplitAltitudeRate(60000.0) < 0.0);
}

// The glide slope is captured from ABOVE, and the test now has the memory that
// its own comment always claimed.
//
// The latch is named for capture from above, and the reason is aerodynamic: the
// outer slope is steeper than this vehicle glides clean, so it is descended onto
// and cannot be climbed to. Nothing in the code remembered whether the vehicle
// had ever BEEN above it, so a vehicle arriving low captured a slope it was
// under and was immediately handed a reference asking it to climb - the one
// thing an unpowered vehicle cannot do.
//
// Observed through what the channel publishes rather than through a test-only
// accessor: below the slope it flies the energy reference, which at the start of
// the straight is far above the glide slope, so the two are easy to tell apart.
TEST(TheGlideSlopeIsNotCapturedFromBelow) {
  VehicleProfile profile;
  CHECK(shippedProfile(profile));

  const Target target = northRunway();
  TaemTerminal terminal;
  std::string error;
  CHECK(terminal.configure(profile, earth(), error));
  const DerivedGeometry &geom = terminal.geometry();

  // At the start of the straight, where capture is allowed to happen, and a
  // long way UNDER the slope the vehicle is supposed to have come down onto.
  const double onTheSlope = geom.finalDistance * std::tan(geom.outerGlideSlope);
  CHECK(onTheSlope > 1000.0);

  VehicleState state = placeAt(target, -geom.finalDistance, 0.0, 0.25 * onTheSlope,
                               160.0, target.heading);
  nav::NavSolution nav = nav::solve(state, target, earth());
  terminal.reset(state, nav, target);
  for (int i = 0; i < 20; ++i) {
    nav = nav::solve(state, target, earth());
    terminal.update(state, nav, target, 0.1);
  }

  // Flying the energy reference, which is well above where the vehicle is, and
  // not the glide slope it has never been above.
  const double published = terminal.diagnostics().referenceAltitude;
  CHECK(published > 0.5 * onTheSlope);
}

// The vehicle from the flight of 2026-09-02, placed where the flare fired.
//
// It was ON its route, on the tangent leg out to the join circle, at 9.8 km of
// altitude - and 4.1 km abeam of the threshold, because the route passes the
// runway on its way to the join. The flare test read that straight-line range
// against its 4.2 km boundary, latched, took the bank from the route, and the
// vehicle landed in a field twelve kilometres out. The distance that sequences
// the approach is the one the vehicle still has to FLY.
TEST(TheFlareReadsTheDistanceAlongTheRouteNotTheCrowsFlight) {
  VehicleProfile profile;
  CHECK(shippedProfile(profile));
  PlanetModel planet = earth();
  const Target target = northRunway();

  TaemTerminal terminal;
  std::string error;
  CHECK(terminal.configure(profile, planet, error));

  // The recording's own numbers, rotated onto the test runway: frame position
  // (-3172, -2743) m, 9794 m of altitude, 242.8 m/s, heading 58.3 degrees off
  // the landing direction - at which the predictor's direct branch returns the
  // straight-line 4193 m, under the 4.2 km flare boundary.
  VehicleState state =
      placeAt(target, -3172.0, -2743.0, 9794.0, 242.8, 58.3 * kDeg);
  const nav::NavSolution nav = nav::solve(state, target, planet);
  terminal.reset(state, nav, target);
  CHECK(terminal.leg() == TaemTerminal::Leg::Prefinal);

  // With 35 km of route still to fly, the straight line to the threshold is
  // irrelevant: no flare, and the touchdown stage does not take the bank.
  terminal.setRouteDistance(35000.0);
  terminal.update(state, nav, target, 0.1);
  CHECK(terminal.leg() == TaemTerminal::Leg::Prefinal);
  CHECK(!terminal.inTouchdownStage());

  // Still short of the boundary along the path: still no flare.
  terminal.setRouteDistance(8000.0);
  terminal.update(state, nav, target, 0.1);
  CHECK(terminal.leg() == TaemTerminal::Leg::Prefinal);

  // On the final straight the two distances agree, and the flare fires where
  // the geometry says the arc begins - by the ROUTE's distance.
  VehicleState onFinal = placeAt(target, -3000.0, 0.0, 900.0, 160.0, 0.0);
  const nav::NavSolution navFinal = nav::solve(onFinal, target, planet);
  terminal.setRouteDistance(3000.0);
  terminal.update(onFinal, navFinal, target, 0.1);
  CHECK(terminal.leg() == TaemTerminal::Leg::Flare);
  CHECK(terminal.inTouchdownStage());
}

// And with NO route - the fallback flight - the old behaviour stands: the
// straight-line predictor sequences the legs, because it is all there is.
TEST(WithoutARouteTheFlareStillFiresOnThePredictedRange) {
  VehicleProfile profile;
  CHECK(shippedProfile(profile));
  PlanetModel planet = earth();
  const Target target = northRunway();

  TaemTerminal terminal;
  std::string error;
  CHECK(terminal.configure(profile, planet, error));

  VehicleState onFinal = placeAt(target, -3000.0, 0.0, 900.0, 160.0, 0.0);
  const nav::NavSolution nav = nav::solve(onFinal, target, planet);
  terminal.reset(onFinal, nav, target);
  terminal.setRouteDistance(-1.0);
  terminal.update(onFinal, nav, target, 0.1);
  CHECK(terminal.leg() == TaemTerminal::Leg::Flare);
}

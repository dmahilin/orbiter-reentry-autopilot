// The lateral law: a line to hold and a width to hold it within.
//
// This is the third lateral law the project has flown and the first with a
// destination in it. The two before it are in the git history and in the
// comments on IGuidance::setAimLine; both were refuted by flying them. What is
// tested here is the property neither had: every reversal is triggered by WHERE
// THE VEHICLE IS, so a reversal that comes out wrong is corrected by the next
// one rather than carried to the ground.

#include <cmath>
#include <fstream>
#include <string>

#include "TestFramework.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/core/guidance/DragProfileGuidance.h"
#include "deorb/core/nav/Nav.h"

using namespace deorb;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr double kRadius = 6371000.0;

VehicleProfile deltaGlider() {
  VehicleProfile profile;
  std::ifstream in(DEORB_DELTAGLIDER_PROFILE);
  std::string error;
  const bool ok = loadVehicleProfile(in, profile, error);
  CHECK(ok);
  return profile;
}

PlanetModel earth() {
  PlanetModel p;
  p.meanRadius = kRadius;
  p.mu = 3.986004418e14;
  p.rotationRate = 7.292115e-5;
  p.surfaceDensity = 1.225;
  p.scaleHeight = 8500.0;
  p.speedOfSoundSL = 340.29;
  std::ifstream in(DEORB_EARTH_ATMOSPHERE);
  std::string error;
  const bool ok = loadAtmosphere(in, p, error);
  CHECK(ok);
  return p;
}

// A vehicle in the middle of an entry, placed a stated distance to the left of
// the line it is meant to be holding. The line runs due east from the equator
// at longitude zero, so "left of it" is north.
VehicleState onEntry(double metresLeftOfLine) {
  VehicleState s;
  s.mass = 13100.0;
  s.groundSpeed = 5000.0;
  s.airspeed = 5000.0;
  s.altitude = 70000.0;
  s.radius = kRadius + s.altitude;
  s.mach = 16.0;
  s.heading = 90.0 * kDeg;  // along the line
  s.fpa = -0.5 * kDeg;
  s.dragAccel = 8.0;
  s.liftAccel = 6.0;
  s.dynPressure = 2000.0;
  s.density = 1.6e-4;
  s.lat = metresLeftOfLine / kRadius;
  s.lon = 0.5;  // some way along it
  return s;
}

// The line: due east from the equator at longitude zero. crossTrackToLine
// counts a point to its left - north of an eastbound course - as positive.
constexpr double kLineLat = 0.0;
constexpr double kLineLon = 0.0;
constexpr double kLineBearing = 90.0 * kDeg;
constexpr double kCorridor = 50000.0;

guidance::DragProfileGuidance configured() {
  guidance::DragProfileGuidance g;
  std::string error;
  const bool ok = g.configure(deltaGlider(), earth(), error);
  CHECK(ok);
  g.setTerminalRange(118000.0);
  g.setAimLine(kLineLat, kLineLon, kLineBearing, kCorridor);
  return g;
}

int signAt(guidance::DragProfileGuidance &g, double metresLeftOfLine) {
  const VehicleState s = onEntry(metresLeftOfLine);
  Target target;
  target.valid = true;
  target.lat = 0.0;
  target.lon = 1.0;
  target.heading = 90.0 * kDeg;
  const nav::NavSolution nav = nav::solve(s, target, earth());
  g.update(s, nav, target, 0.1);
  return g.diagnostics().bankSign;
}

}  // namespace

TEST(TheCorridorReversesAtItsEdgesAndHoldsBetweenThem) {
  guidance::DragProfileGuidance g = configured();

  // Out past the left edge: bank right, to come back.
  CHECK(signAt(g, 80000.0) == 1);

  // Walking back in, the sign is HELD all the way across the corridor and does
  // not flip at the centreline. That is what makes this a weave rather than a
  // chatter: reversing on every zero crossing would spend propellant and shake
  // the vehicle for no guidance benefit.
  CHECK(signAt(g, 40000.0) == 1);
  CHECK(signAt(g, 0.0) == 1);
  CHECK(signAt(g, -40000.0) == 1);

  // And out past the right edge it reverses.
  CHECK(signAt(g, -80000.0) == -1);
  CHECK(signAt(g, -40000.0) == -1);
  CHECK(signAt(g, 0.0) == -1);
  CHECK(signAt(g, 49000.0) == -1);
  CHECK(signAt(g, 51000.0) == 1);
}

TEST(TheCorridorPublishesWhereTheVehicleIsAcrossIt) {
  guidance::DragProfileGuidance g = configured();

  signAt(g, 30000.0);
  CHECK_NEAR(g.diagnostics().aimCrossTrack, 30000.0, 50.0);
  CHECK_NEAR(g.diagnostics().aimCorridor, kCorridor, 1e-9);
  CHECK(!g.diagnostics().lateralReversalPending);

  signAt(g, -70000.0);
  CHECK_NEAR(g.diagnostics().aimCrossTrack, -70000.0, 100.0);
  CHECK(g.diagnostics().lateralReversalPending);
}

// Without a plan there is no line, and the strategy flies the way it always
// did. A guidance asked to fly with no destination should not refuse to fly.
TEST(WithoutALineTheDeadbandStillGoverns) {
  guidance::DragProfileGuidance g;
  std::string error;
  CHECK(g.configure(deltaGlider(), earth(), error));
  g.setTerminalRange(118000.0);
  g.setAimLine(0.0, 0.0, 0.0, 0.0);

  // A target far to the left of the heading: the deadband law banks left to
  // null the azimuth error, and publishes no corridor at all.
  VehicleState s = onEntry(0.0);
  Target target;
  target.valid = true;
  target.lat = 0.3;  // well north of the eastbound track
  target.lon = 1.0;
  target.heading = 90.0 * kDeg;
  const nav::NavSolution nav = nav::solve(s, target, earth());
  g.update(s, nav, target, 0.1);

  CHECK(nav.azimuthError > 0.0);   // pointing right of the target
  CHECK(g.diagnostics().bankSign == -1);  // so bank left
  CHECK_NEAR(g.diagnostics().aimCorridor, 0.0, 1e-9);
  CHECK_NEAR(g.diagnostics().aimCrossTrack, 0.0, 1e-9);
}

// The corridor is a width and nothing else. Halving it halves the excursion the
// vehicle is allowed, which is the whole content of the parameter and the
// reason it is the one number in this channel worth measuring.
TEST(TheCorridorWidthIsTheOnlyThingThatDecidesTheWeave) {
  guidance::DragProfileGuidance wide = configured();
  guidance::DragProfileGuidance narrow;
  std::string error;
  CHECK(narrow.configure(deltaGlider(), earth(), error));
  narrow.setTerminalRange(118000.0);
  narrow.setAimLine(kLineLat, kLineLon, kLineBearing, 25000.0);

  // At 30 km off the line the wide corridor is still holding and the narrow one
  // has already reversed.
  signAt(wide, 80000.0);
  signAt(narrow, 80000.0);
  CHECK(signAt(wide, 30000.0) == 1);
  CHECK(signAt(narrow, 30000.0) == 1);
  CHECK(signAt(wide, -30000.0) == 1);
  CHECK(signAt(narrow, -30000.0) == -1);
}

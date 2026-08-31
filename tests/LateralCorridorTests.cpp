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
  // The entry attitude. It was left at zero here for as long as the lateral
  // law only needed a position and a heading, and that stopped being true when
  // the law started asking how hard the vehicle can turn: at zero angle of
  // attack this airframe has no lift, so it has no lateral acceleration, and a
  // vehicle that cannot turn is correctly refused the position law. Forty
  // degrees is the attitude the entry is actually flown at.
  s.aoa = 40.0 * kDeg;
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

// The reversal has to be commanded EARLY, and the edge cases of "early" are
// where a lead term goes wrong.
//
// Switching at the edge itself was flown and measured on the Habana deorbit of
// 2026-08-31: four reversals commanded exactly on a 50 km edge, and the vehicle
// ran to 115.6, 220.0, 204.0 and 192.9 km - the largest 4.4 times the band it
// was supposed to be holding. The corridor width was controlling nothing; the
// roll inertia was.

namespace {

// A state in a REAL TURN, taken from the Habana entry of 2026-08-31 at
// t = 4300 s: 1451 m/s at 42 km, where the flown bank was 31 degrees.
//
// The high, fast state the tests above use is wings-level and cannot be used
// here: at 5000 m/s and 70 km the vertical channel needs more lift than the
// vehicle has, cos(bank) clamps at one, and the commanded bank is exactly zero.
// A vehicle with no turn has nothing to reverse and correctly gets no lead, so
// a lead test flown from there measures nothing.
VehicleState inATurn(double metresLeftOfLine) {
  VehicleState s;
  s.mass = 13100.0;
  s.groundSpeed = 1451.0;
  s.airspeed = 1451.0;
  s.altitude = 42000.0;
  s.radius = kRadius + s.altitude;
  s.mach = 4.8;
  s.heading = 90.0 * kDeg;
  s.fpa = -2.0 * kDeg;
  s.dragAccel = 4.2;
  s.liftAccel = 5.0;
  s.dynPressure = 2600.0;
  s.density = 2.5e-3;
  s.aoa = 12.0 * kDeg;
  s.lat = metresLeftOfLine / kRadius;
  s.lon = 0.5;
  return s;
}

// A state that is heading OUT of the corridor at a stated angle, at a stated
// distance to the left of the line, in a real turn.
VehicleState leaving(double metresLeftOfLine, double outwardDeg) {
  VehicleState s = inATurn(metresLeftOfLine);
  // Left of an eastbound line, so heading NORTH of east is heading further out.
  s.heading = (90.0 - outwardDeg) * kDeg;
  return s;
}

int signFor(guidance::DragProfileGuidance &g, const VehicleState &s) {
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

TEST(TheReversalIsCommandedBeforeTheEdgeWhenTheVehicleIsLeaving) {
  guidance::DragProfileGuidance g = configured();

  // Established in a real turn first. The prediction is made for the bank the
  // vehicle is actually flying, so a vehicle that has not banked yet gets no
  // lead - correctly, since it has no turn to reverse - and the first reversal
  // out of wings level is late by one roll time. Flying a few cycles is what
  // establishes it, and it is what flight does.
  for (int i = 0; i < 300; ++i) signFor(g, leaving(-80000.0, -8.0));

  // Walk outwards and find where the sign actually flips. The number is not
  // guessed here: what is asserted is that it flips STRICTLY INSIDE the edge,
  // by about the excursion the law predicts, and never so early that the weave
  // collapses onto the centreline.
  double flippedAt = 0.0;
  for (double y = 20000.0; y <= 60000.0; y += 250.0) {
    if (signFor(g, leaving(y, 8.0)) == 1) {
      flippedAt = y;
      break;
    }
  }
  CHECK(flippedAt > 0.0);              // it does reverse
  CHECK(flippedAt < kCorridor);        // and before the edge, which is the point
  CHECK(flippedAt > 0.5 * kCorridor);  // but not so early it stops being a weave

  // The lead is published, positive, no larger than the corridor, and it is
  // what moved the switch: the two agree to the resolution of the sweep.
  const double lead = g.diagnostics().aimLead;
  CHECK(lead > 0.0);
  CHECK(lead <= kCorridor + 1e-9);
  CHECK_NEAR(flippedAt, kCorridor - lead, 500.0);
}

TEST(ComingBackTowardsTheLineNeedsNoLeadAtAll) {
  guidance::DragProfileGuidance g = configured();

  // Left of the line but heading back towards it: a lead here would reverse the
  // sign early and start the hunt the whole design is meant to end.
  for (int i = 0; i < 300; ++i) signFor(g, leaving(80000.0, 8.0));
  VehicleState back = leaving(30000.0, -8.0);  // south of east: closing
  signFor(g, back);
  CHECK_NEAR(g.diagnostics().aimLead, 0.0, 1e-9);
  CHECK(g.diagnostics().bankSign == 1);  // held, not flipped again
}

TEST(TheLeadCannotSwallowTheWholeCorridor) {
  guidance::DragProfileGuidance g = configured();

  // Almost no air: the arrest term divides by a lateral acceleration that is
  // not there. Unclamped it returns thousands of kilometres and the vehicle
  // would reverse on the centreline every cycle - a shimmy, not a weave.
  VehicleState thin = leaving(1000.0, 20.0);
  thin.dragAccel = 0.0;
  thin.liftAccel = 0.0;
  thin.dynPressure = 0.0;
  signFor(g, thin);
  CHECK(g.diagnostics().aimLead <= kCorridor + 1e-9);

  // With the lead at the full corridor the edge is zero, so the sign follows
  // which side of the LINE the vehicle is on, and it is still a decision rather
  // than a NaN or a hold-for-ever.
  CHECK(g.diagnostics().bankSign == 1 || g.diagnostics().bankSign == -1);
}

TEST(TheLeadSurvivesTheDegenerateStates) {
  guidance::DragProfileGuidance g = configured();

  // Exactly on the line, exactly along it: nothing outward, so nothing to lead.
  VehicleState onLine = onEntry(0.0);
  signFor(g, onLine);
  CHECK_NEAR(g.diagnostics().aimLead, 0.0, 1e-9);

  // Stopped. Every term that divides by speed or by drag has to survive it.
  VehicleState stopped = onEntry(20000.0);
  stopped.groundSpeed = 0.0;
  stopped.airspeed = 0.0;
  stopped.dragAccel = 0.0;
  signFor(g, stopped);
  CHECK(g.diagnostics().aimLead >= 0.0);
  CHECK(g.diagnostics().aimLead <= kCorridor + 1e-9);

  // Straight across the line at ninety degrees, which is the largest outward
  // rate there is - and therefore the case the position law cannot serve. The
  // excursion it would need is far past the corridor, so the azimuth law takes
  // over and there is no lead to apply.
  VehicleState across = leaving(10000.0, 90.0);
  for (int i = 0; i < 200; ++i) signFor(g, across);
  CHECK(!g.diagnostics().lateralPositionLaw);
  CHECK_NEAR(g.diagnostics().aimLead, 0.0, 1e-9);
  CHECK(g.diagnostics().aimExcursion > kCorridor);
}

// The crossover between the two lateral laws, which is the one thing that
// decides whether the corridor means anything at a given speed.
//
// It carries no constant. The position law flies where the predicted excursion
// FITS in the corridor and the azimuth law flies where it does not, so the
// switch falls exactly where holding a position stops being possible. Measured
// on the entry of 2026-08-31, before this existed: the vehicle was inside its
// stated +-50 km corridor for 5.6 per cent of one descent and wandered to 369
// km either side, with a reversal pending 97 per cent of the time.
TEST(ThePositionLawFliesOnlyWhereItsExcursionFitsTheCorridor) {
  guidance::DragProfileGuidance g = configured();

  // Barely leaving the line: a small outward rate is arrested in metres, so the
  // corridor is holdable and the position law has it.
  // Two hundred steps because the bank the prediction uses is the one the
  // guidance settled on, and it takes that long to settle. With the bank still
  // at zero there is no lateral acceleration and no turn to predict, which is
  // true and is not what this test is about.
  VehicleState gentle = leaving(10000.0, 0.2);
  for (int i = 0; i < 200; ++i) signFor(g, gentle);
  CHECK(g.diagnostics().lateralPositionLaw);
  CHECK(g.diagnostics().aimExcursion < kCorridor);

  // Leaving hard: the excursion runs past the band, so the azimuth law takes
  // the sign and the corridor numbers are still published for the record.
  VehicleState hard = leaving(10000.0, 40.0);
  for (int i = 0; i < 200; ++i) signFor(g, hard);
  CHECK(!g.diagnostics().lateralPositionLaw);
  CHECK(g.diagnostics().aimExcursion > kCorridor);
  CHECK_NEAR(g.diagnostics().aimCorridor, kCorridor, 1e-9);
  CHECK(g.diagnostics().bankSign == 1 || g.diagnostics().bankSign == -1);
}

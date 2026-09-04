// Flying a planned route.
//
// The properties here are the ones the old leg machinery failed to have, and
// each of them can be traced to a flight: a vehicle told to turn onto a circle
// it was not on, a route whose legs disagreed about which was in force, an arc
// flown wide by exactly the bank the arc needed.

#include <cmath>
#include <fstream>
#include <string>
#include <vector>

#include "TestFramework.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/core/plan/Route.h"
#include "deorb/core/guidance/DragProfileGuidance.h"
#include "deorb/core/nav/Nav.h"
#include "deorb/core/terminal/RouteTracker.h"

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
  p.surfaceDensity = 1.225;
  p.scaleHeight = 8500.0;
  p.speedOfSoundSL = 340.29;
  return p;
}

terminal::RouteTracker tracker() {
  terminal::RouteTracker t;
  t.configure(deltaGlider(), earth());
  return t;
}

// A straight route east, then a left arc, then a straight north. Simple enough
// that every number in the test can be worked out by hand.
plan::Route squareCorner() {
  plan::Route r;
  r.valid = true;
  r.joinDistance = 0.0;

  plan::RouteLeg line;
  line.kind = plan::RouteLeg::Kind::Line;
  line.startX = -20000.0;
  line.startY = 0.0;
  line.endX = 0.0;
  line.endY = 0.0;
  line.length = 20000.0;
  line.entrySpeed = 200.0;
  r.legs.push_back(line);

  // A quarter circle turning left, centre due north of the corner.
  //
  // Eight kilometres of radius because at two hundred metres a second that is a
  // turn of about twenty-seven degrees of bank - inside the forty the vehicle
  // has, and near the thirty the route builder plans at. A four kilometre arc
  // was tried first and needs 45.5 degrees, so the tracker rightly clamped it
  // and the test was measuring the clamp instead of the law.
  plan::RouteLeg arc;
  arc.kind = plan::RouteLeg::Kind::Arc;
  arc.startX = 0.0;
  arc.startY = 0.0;
  arc.endX = 8000.0;
  arc.endY = 8000.0;
  arc.centreX = 0.0;
  arc.centreY = 8000.0;
  arc.radius = 8000.0;
  arc.direction = 1;  // anticlockwise
  arc.length = 0.5 * kPi * 8000.0;
  arc.entrySpeed = 200.0;
  r.legs.push_back(arc);

  plan::RouteLeg out;
  out.kind = plan::RouteLeg::Kind::Line;
  out.startX = 8000.0;
  out.startY = 8000.0;
  out.endX = 8000.0;
  out.endY = 18000.0;
  out.length = 10000.0;
  out.entrySpeed = 200.0;
  r.legs.push_back(out);

  r.totalLength = line.length + arc.length + out.length;
  return r;
}

}  // namespace

TEST(TheLegInForceIsDecidedByGeometryAndNotByAConditionOnHeading) {
  const terminal::RouteTracker t = tracker();
  const plan::Route r = squareCorner();

  // Halfway along the first straight, pointing along it.
  terminal::RouteTrackerState s = t.update(r, -10000.0, 0.0, 90.0 * kDeg, 200.0);
  CHECK(s.valid);
  CHECK(s.leg == 0);
  CHECK_NEAR(s.alongLeg, 10000.0, 1.0);

  // On the arc, a quarter of the way round it. Nothing about the vehicle's
  // heading is consulted: it is where it is.
  const double a = 45.0 * kDeg;
  s = t.update(r, 8000.0 * std::sin(a), 8000.0 - 8000.0 * std::cos(a), 45.0 * kDeg, 200.0);
  CHECK(s.leg == 1);
  CHECK_NEAR(s.alongLeg, 8000.0 * a, 5.0);

  // And on the last straight.
  s = t.update(r, 8000.0, 13000.0, 0.0, 200.0);
  CHECK(s.leg == 2);
  CHECK_NEAR(s.alongLeg, 5000.0, 1.0);
  CHECK(s.onFinalTurn);
}

TEST(TheCrossTrackIsPositiveToTheLeftOfThePath) {
  const terminal::RouteTracker t = tracker();
  const plan::Route r = squareCorner();

  // The first leg runs east, so north of it is to the left.
  const terminal::RouteTrackerState north =
      t.update(r, -10000.0, 800.0, 90.0 * kDeg, 200.0);
  CHECK_NEAR(north.crossTrack, 800.0, 1.0);

  const terminal::RouteTrackerState south =
      t.update(r, -10000.0, -800.0, 90.0 * kDeg, 200.0);
  CHECK_NEAR(south.crossTrack, -800.0, 1.0);

  // Outside a left-hand arc is to the right of the path, so negative. Half a
  // kilometre beyond the circle, level with its midpoint.
  const terminal::RouteTrackerState outside =
      t.update(r, 6010.0, 1990.0, 45.0 * kDeg, 200.0);
  CHECK(outside.leg == 1);
  CHECK(outside.crossTrack < 0.0);
}

TEST(AnArcNeedsBankEvenWhenItIsFlownExactly) {
  const terminal::RouteTracker t = tracker();
  const plan::Route r = squareCorner();
  const double speed = 200.0;
  const double g = 3.986004418e14 / (kRadius * kRadius);

  // Exactly on the arc and exactly along it.
  const double a = 30.0 * kDeg;
  const double x = 8000.0 * std::sin(a);
  const double y = 8000.0 - 8000.0 * std::cos(a);
  const terminal::RouteTrackerState s = t.update(r, x, y, (90.0 - 30.0) * kDeg, speed);

  CHECK(s.leg == 1);
  CHECK_NEAR(s.crossTrack, 0.0, 1.0);

  // The bank the turn itself needs, and the command equal to it. Without this
  // the tracker would fly every arc wide by exactly the bank the arc needed and
  // then earn it back through the offset - a lag dressed up as a loop.
  //
  // NEGATIVE, because the arc is anticlockwise and an anticlockwise turn is a
  // turn to the left, and a left turn is a left bank. This test asserted the
  // positive value until 2026-09-01 and so agreed with the tracker's own
  // inverted sign, which is how a whole flight was banked the wrong way with
  // the suite green.
  const double expected = -std::atan(speed * speed / (g * 8000.0));
  CHECK_NEAR(s.feedForwardBank, expected, 1e-6);
  CHECK_NEAR(s.commandedBank, expected, 1e-3);
}

TEST(AStraightNeedsNoBankWhenItIsFlownExactly) {
  const terminal::RouteTracker t = tracker();
  const plan::Route r = squareCorner();
  const terminal::RouteTrackerState s = t.update(r, -10000.0, 0.0, 90.0 * kDeg, 200.0);
  CHECK_NEAR(s.feedForwardBank, 0.0, 1e-9);
  CHECK_NEAR(s.commandedBank, 0.0, 1e-9);
}

TEST(TheCorrectionTurnsTowardsThePathAndNeverPastTheLimit) {
  const terminal::RouteTracker t = tracker();
  const VehicleProfile profile = deltaGlider();
  const plan::Route r = squareCorner();

  // Left of the first leg and flying parallel to it: the vehicle must turn
  // right, which is a positive bank in this project's convention.
  const terminal::RouteTrackerState left =
      t.update(r, -10000.0, 1500.0, 90.0 * kDeg, 200.0);
  CHECK(left.commandedBank > 0.0);

  const terminal::RouteTrackerState right =
      t.update(r, -10000.0, -1500.0, 90.0 * kDeg, 200.0);
  CHECK(right.commandedBank < 0.0);

  // Far off, and the demand saturates rather than running away. Away from the
  // last turn the ceiling is the load one, since 2026-09-04: the operational
  // forty degrees is for the alignment turn near the ground, and applying it
  // to the whole route meant a turn planned at the load ceiling could never be
  // flown.
  const double loadBank = std::acos(1.0 / profile.maxLoadFactor);
  const double away = std::max(profile.approachBankLimit, loadBank);
  const terminal::RouteTrackerState far =
      t.update(r, -10000.0, 40000.0, 90.0 * kDeg, 300.0);
  CHECK(std::fabs(far.commandedBank) <= away + 1e-9);
  CHECK(std::fabs(far.commandedBank) > profile.approachBankLimit);

  // Even on an arc, where the feed forward has already spent some of the
  // margin, the total stays inside the ceiling that applies there.
  const terminal::RouteTrackerState onArc =
      t.update(r, 6010.0, 1990.0, 45.0 * kDeg, 300.0);
  CHECK(std::fabs(onArc.commandedBank) <=
        (onArc.onFinalTurn ? profile.approachBankLimit : away) + 1e-9);
}

TEST(ClosingTheOffsetIsRewardedRatherThanTheOffsetItself) {
  const terminal::RouteTracker t = tracker();
  const plan::Route r = squareCorner();

  // Two vehicles the same distance off the path: one flying parallel to it, one
  // already closing hard. The one closing is asked for less bank, because the
  // quantity that must go to zero is where it will BE, not where it is.
  const terminal::RouteTrackerState parallel =
      t.update(r, -10000.0, 400.0, 90.0 * kDeg, 200.0);
  const terminal::RouteTrackerState closing =
      t.update(r, -10000.0, 400.0, 110.0 * kDeg, 200.0);

  CHECK(parallel.crossTrack > 0.0);
  CHECK_NEAR(closing.crossTrack, parallel.crossTrack, 1e-9);
  CHECK(closing.crossRate < 0.0);
  CHECK(closing.commandedBank < parallel.commandedBank);
}

TEST(TheRemainingLengthIsTheSumOfTheLegsAndFallsAlongTheRoute) {
  // The final straight is a real leg since 2026-09-01, so the remaining
  // distance is the legs' own sum - joinDistance is not added on top, which on
  // a real route would count the straight twice.
  const terminal::RouteTracker t = tracker();
  plan::Route r = squareCorner();
  r.joinDistance = 15000.0;

  const terminal::RouteTrackerState start =
      t.update(r, -20000.0, 0.0, 90.0 * kDeg, 200.0);
  CHECK_NEAR(start.remaining, r.totalLength, 1.0);

  const terminal::RouteTrackerState later =
      t.update(r, -5000.0, 0.0, 90.0 * kDeg, 200.0);
  CHECK_NEAR(later.remaining, r.totalLength - 15000.0, 1.0);
  CHECK(later.remaining < start.remaining);
}

TEST(AMovedRouteIsNotAStepInTheError) {
  const terminal::RouteTracker t = tracker();
  plan::Route r = squareCorner();

  // The planner re-solves the join every cycle while the vehicle is on the
  // first legs, so the route moves under the tracker by design. The tracker
  // holds no geometry of its own, so it simply answers about whichever route it
  // is handed - and here the same vehicle on a route shifted a kilometre reads
  // a cross track shifted by exactly that and nothing else.
  const terminal::RouteTrackerState before =
      t.update(r, -10000.0, 0.0, 90.0 * kDeg, 200.0);

  for (plan::RouteLeg &leg : r.legs) {
    leg.startY += 1000.0;
    leg.endY += 1000.0;
    leg.centreY += 1000.0;
  }
  const terminal::RouteTrackerState after =
      t.update(r, -10000.0, 0.0, 90.0 * kDeg, 200.0);

  CHECK_NEAR(before.crossTrack, 0.0, 1.0);
  CHECK_NEAR(after.crossTrack, -1000.0, 1.0);
  CHECK(after.leg == before.leg);
}

TEST(APathThatPassesCloseToItselfDoesNotSendTheVehicleBackwards) {
  const terminal::RouteTracker t = tracker();

  // A route whose last leg runs back alongside its first - a loop, which is
  // what a large surplus of energy produces. A tracker choosing the nearest leg
  // without regard to order would put a vehicle near the end back on the
  // beginning; taking them in order and preferring the first match keeps it
  // moving forwards.
  plan::Route r;
  r.valid = true;
  plan::RouteLeg a;
  a.kind = plan::RouteLeg::Kind::Line;
  a.startX = 0.0;
  a.startY = 0.0;
  a.endX = 30000.0;
  a.endY = 0.0;
  a.length = 30000.0;
  r.legs.push_back(a);

  plan::RouteLeg turn;
  turn.kind = plan::RouteLeg::Kind::Arc;
  turn.startX = 30000.0;
  turn.startY = 0.0;
  turn.endX = 30000.0;
  turn.endY = 2000.0;
  turn.centreX = 30000.0;
  turn.centreY = 1000.0;
  turn.radius = 1000.0;
  turn.direction = 1;
  turn.length = kPi * 1000.0;
  r.legs.push_back(turn);

  plan::RouteLeg back;
  back.kind = plan::RouteLeg::Kind::Line;
  back.startX = 30000.0;
  back.startY = 2000.0;
  back.endX = 0.0;
  back.endY = 2000.0;
  back.length = 30000.0;
  r.legs.push_back(back);
  r.totalLength = 60000.0 + kPi * 1000.0;

  // Midway out, a little north of the outbound leg but much nearer to it than
  // to the return leg: the outbound leg wins and the vehicle keeps going.
  const terminal::RouteTrackerState out =
      t.update(r, 15000.0, 300.0, 90.0 * kDeg, 200.0);
  CHECK(out.leg == 0);

  // And on the way home it is on the return leg, with more than half the route
  // already behind it.
  const terminal::RouteTrackerState home =
      t.update(r, 15000.0, 2000.0, 270.0 * kDeg, 200.0);
  CHECK(home.leg == 2);
  CHECK(home.remaining < 0.5 * r.totalLength);
}

// The lever swap, checked on the guidance itself rather than on the pieces.
//
// Below the attitude hold Mach a route takes the bank, the attitude and the
// brake; above it nothing changes, because up there the attitude is thermal
// protection and bank is the drag loop's only lever. And with a route in force
// the profile solves its scale against the ROUTE's length, turns included,
// instead of a great circle that charges for none of them.
TEST(TheLeverSwapHappensBelowTheHoldMachAndNowhereElse) {
  VehicleProfile profile;
  {
    std::ifstream in(DEORB_DELTAGLIDER_PROFILE);
    std::string error;
    CHECK(loadVehicleProfile(in, profile, error));
  }
  PlanetModel planet = earth();
  planet.surfaceDensity = 1.225;
  planet.scaleHeight = 8500.0;
  planet.speedOfSoundSL = 340.29;

  guidance::DragProfileGuidance g;
  std::string error;
  CHECK(g.configure(profile, planet, error));
  g.setTerminalRange(118000.0);

  VehicleState s;
  s.lat = 28.6 * kDeg;
  s.lon = -80.7 * kDeg;
  s.altitude = kRadius + 30000.0;
  s.radius = s.altitude;
  s.groundSpeed = 900.0;
  s.airspeed = 900.0;
  s.mass = 12000.0;
  s.aoa = profile.entryAoa;
  s.dragAccel = 2.0;
  s.liftAccel = 2.0;
  s.dynPressure = 3000.0;
  s.heading = 45.0 * kDeg;

  nav::NavSolution navSolution;
  navSolution.rangeToGo = 200000.0;

  Target target;
  target.valid = true;
  target.lat = 28.6 * kDeg;
  target.lon = -80.68 * kDeg;

  const double routeBank = 0.31;
  g.setRouteCommand(true, routeBank, profile.taemAoa, 0.4, 150000.0);

  // Below the TERMINAL Mach the route owns all three. That gate moved from
  // entry_aoa_hold_mach to taem_mach on 2026-09-01: the attitude hold and the
  // handover are two different questions and were one number.
  s.mach = profile.guidance.taemMach - 1.0;
  // The gate is a SPEED against the interface conversion now, so the fixture
  // has to be subsonic in m/s as well as in Mach.
  s.groundSpeed = 300.0;
  s.airspeed = 300.0;
  Command below = g.update(s, navSolution, target, 0.1);
  CHECK_NEAR(below.bank, routeBank, 1e-9);
  CHECK_NEAR(below.aoa, profile.taemAoa, 1e-9);
  CHECK_NEAR(below.speedbrake, 0.4, 1e-9);

  // Above it the route is ignored: the attitude is thermal protection and the
  // bank is the drag loop's.
  // Above the HOLD Mach, so this checks both halves at once: the route is
  // ignored because the vehicle is above taem_mach, and the attitude is thermal
  // protection because it is above entry_aoa_hold_mach. Between the two the
  // route is still ignored but the attitude is spendable, which is a different
  // property and not this test's.
  s.mach = profile.entryAoaHoldMach + 2.0;
  s.groundSpeed = 2800.0;
  s.airspeed = 2800.0;
  Command above = g.update(s, navSolution, target, 0.1);
  CHECK_NEAR(above.aoa, profile.entryAoa, 1e-6);
  CHECK(std::fabs(above.bank - routeBank) > 1e-6 || std::fabs(routeBank) < 1e-9);

  // And with no route at all the behaviour below the hold Mach is the old one.
  g.setRouteCommand(false, 0.0, 0.0, 0.0, 0.0);
  s.mach = profile.guidance.taemMach - 1.0;
  s.groundSpeed = 900.0;
  s.airspeed = 900.0;
  Command none = g.update(s, navSolution, target, 0.1);
  CHECK(std::fabs(none.bank - routeBank) > 1e-6 || std::fabs(routeBank) < 1e-9);
}

// Choosing among the four approaches to a runway.
//
// The tests set up situations where the right answer is obvious to a human and
// check the selector agrees: a strong wind down the runway, a vehicle sitting
// on one side, a vehicle with far too much energy. A selector that only ever
// picks the nearest threshold would pass none of them.

#include <cmath>
#include <sstream>
#include <string>
#include <vector>

#include "TestFramework.h"
#include "deorb/core/nav/Nav.h"
#include "deorb/core/nav/Runway.h"
#include "deorb/core/nav/Wind.h"
#include "deorb/core/terminal/ApproachSelector.h"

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

// A runway running exactly north-south, so the geometry in the tests is easy to
// reason about: end 0 lands due north, end 1 due south.
nav::Runway northSouthRunway() {
  nav::Runway rw;
  rw.valid = true;
  rw.elevation = 0.0;
  rw.length = 4000.0;
  rw.width = 100.0;

  const double halfLength = 2000.0;
  // End 0 is the southern threshold; landing from it flies north.
  nav::destination(0.0, 0.0, kPi, halfLength, kRadius, rw.end[0].lat, rw.end[0].lon);
  nav::destination(0.0, 0.0, 0.0, halfLength, kRadius, rw.end[1].lat, rw.end[1].lon);
  rw.end[0].heading = 0.0;   // north
  rw.end[1].heading = kPi;   // south
  return rw;
}

HacGeometry geometry() {
  HacGeometry hac;
  hac.radius = 4700.0;
  hac.radiusGain = 2350.0;
  hac.finalDistance = 9400.0;
  hac.outerGlideSlope = 17.0 * kDeg;
  hac.innerGlideSlope = 3.0 * kDeg;
  hac.approachSpeed = 180.0;
  // The whole path, as the terminal strategy publishes it, because the
  // selection now prices approaches against the same definition that is flown.
  hac.steepAim = 2000.0;
  hac.touchdownAim = 670.0;
  hac.flareEntry = 220.0;
  hac.flareStart = hac.steepAim + hac.flareEntry / std::tan(hac.outerGlideSlope);
  hac.flareEnd = 216.0;
  return hac;
}

VehicleProfile vehicle() {
  VehicleProfile p;
  p.referenceArea = 90.0;
  p.speedbrakeDragArea = 4.0;
  p.taemAoa = 10.0 * kDeg;
  std::string error;
  p.aero.set({0.2, 1.0}, {0.0, 20.0 * kDeg}, {0.1, 0.1, 1.0, 1.0}, {0.02, 0.02, 0.4, 0.4},
             error);
  return p;
}

// A vehicle a stated distance south of the runway centre, at a stated height,
// so the tests can place it deliberately.
VehicleState approaching(double southMetres, double eastMetres, double altitude,
                         double speed) {
  VehicleState s;
  double lat = 0.0, lon = 0.0;
  nav::destination(0.0, 0.0, kPi, southMetres, kRadius, lat, lon);
  double lat2 = lat, lon2 = lon;
  if (eastMetres != 0.0) {
    nav::destination(lat, lon, eastMetres > 0.0 ? 0.5 * kPi : -0.5 * kPi,
                     std::fabs(eastMetres), kRadius, lat2, lon2);
  }
  s.lat = lat2;
  s.lon = lon2;
  s.altitude = altitude;
  s.radius = kRadius + altitude;
  s.groundSpeed = speed;
  s.heading = 0.0;
  return s;
}

ApproachSelector makeSelector() {
  ApproachSelector selector;
  selector.configure(vehicle(), earth(), geometry());
  return selector;
}

}  // namespace

TEST(SelectorConsidersAllFourApproaches) {
  const ApproachSelector selector = makeSelector();
  const nav::Runway rw = northSouthRunway();
  const nav::NoWind still;
  const VehicleState state = approaching(60000.0, 0.0, 12000.0, 200.0);

  std::vector<ApproachOption> options;
  selector.select(rw, state, still, &options);
  CHECK(options.size() == 4);

  // Two ends, two sides, all distinct.
  int seen = 0;
  for (const ApproachOption &o : options) {
    seen |= 1 << (o.runwayEnd * 2 + (o.hacSide > 0 ? 1 : 0));
  }
  CHECK(seen == 0x0F);
}

TEST(StrongWindDecidesWhichEndToLandOn) {
  const ApproachSelector selector = makeSelector();
  const nav::Runway rw = northSouthRunway();

  // Abeam the middle of the runway, well off to one side. From here the two
  // ends are geometrically identical: the same 64 km of ground track and the
  // same 198 degrees of turn, mirrored. Nothing but the wind can separate
  // them, which is what makes this a test of the wind term rather than of the
  // energy term shouting louder.
  const VehicleState state = approaching(0.0, 40000.0, 19000.0, 200.0);

  // Wind from the north: landing north, on end 0, is into wind.
  const nav::LayeredWind northerly = nav::LayeredWind::fromBearing(25.0, 0.0);
  const ApproachOption intoNortherly = selector.select(rw, state, northerly);
  CHECK(intoNortherly.runwayEnd == 0);
  CHECK(intoNortherly.headwind > 20.0);

  // Reverse the wind and the choice must reverse with it, from the same
  // position: this is the wind deciding, not the geometry.
  const nav::LayeredWind southerly = nav::LayeredWind::fromBearing(25.0, kPi);
  const ApproachOption intoSoutherly = selector.select(rw, state, southerly);
  CHECK(intoSoutherly.runwayEnd == 1);
  CHECK(intoSoutherly.headwind > 20.0);
}

TEST(AlignmentCircleGoesOnTheSideTheVehicleIsAlreadyOn) {
  const ApproachSelector selector = makeSelector();
  const nav::Runway rw = northSouthRunway();
  const nav::NoWind still;

  // Well off to the east, approaching from the south. Landing north, east is
  // the vehicle's right, so the circle belongs on the right.
  const VehicleState east = approaching(60000.0, 25000.0, 12000.0, 200.0);
  const ApproachOption fromEast = selector.select(rw, east, still);

  const VehicleState west = approaching(60000.0, -25000.0, 12000.0, 200.0);
  const ApproachOption fromWest = selector.select(rw, west, still);

  // Whatever end each picks, the two must not choose the same side: a vehicle
  // to the east and one to the west cannot both be better served by the same
  // circle.
  CHECK(fromEast.hacSide != fromWest.hacSide);
}

TEST(TooLittleEnergyIsRejectedRatherThanFlown) {
  const ApproachSelector selector = makeSelector();
  const nav::Runway rw = northSouthRunway();
  const nav::NoWind still;

  // A long way out and very low: nothing can reach.
  const VehicleState state = approaching(200000.0, 0.0, 2000.0, 150.0);

  std::vector<ApproachOption> options;
  selector.select(rw, state, still, &options);
  for (const ApproachOption &o : options) {
    CHECK(!o.feasible);
    CHECK(std::string(o.rejection).find("energy") != std::string::npos);
  }
}

TEST(SurplusEnergyBuysALongerApproachRatherThanACloserOne) {
  const ApproachSelector selector = makeSelector();
  const nav::Runway rw = northSouthRunway();
  const nav::NoWind still;

  // Deliberately high and fast for the distance: the vehicle has energy it must
  // get rid of, and the only way to spend it is to fly further or turn more.
  const VehicleState rich = approaching(60000.0, 0.0, 34000.0, 320.0);

  std::vector<ApproachOption> options;
  const ApproachOption best = selector.select(rw, rich, still, &options);

  double shortest = 1e30;
  for (const ApproachOption &o : options) shortest = std::min(shortest, o.requiredRange);

  // Picking the nearest threshold with surplus energy is the mistake this whole
  // selection exists to avoid: it arrives with energy and nothing left to spend
  // it on, which is an overshoot.
  CHECK(best.requiredRange > shortest);
}

TEST(ScarceEnergyPicksTheShortestApproachAvailable) {
  const ApproachSelector selector = makeSelector();
  const nav::Runway rw = northSouthRunway();
  const nav::NoWind still;

  // Low for the distance: now the shortest way home is the right answer, and
  // the same selector has to reach the opposite conclusion.
  const VehicleState poor = approaching(60000.0, 0.0, 21000.0, 180.0);

  std::vector<ApproachOption> options;
  const ApproachOption best = selector.select(rw, poor, still, &options);

  double shortest = 1e30;
  for (const ApproachOption &o : options) shortest = std::min(shortest, o.requiredRange);
  CHECK_NEAR(best.requiredRange, shortest, 1.0);
}

TEST(RangeAroundTheSpiralExceedsTheStraightLine) {
  const nav::Runway rw = northSouthRunway();
  const HacGeometry hac = geometry();
  const Target target = rw.target(0);

  const VehicleState state = approaching(60000.0, 0.0, 12000.0, 200.0);
  double turnAngle = 0.0, turnRadius = 0.0;
  const double around =
      groundTrackRange(target, 1, hac, state.lat, state.lon, kRadius, turnAngle, turnRadius);
  const double direct =
      nav::greatCircleRange(state.lat, state.lon, target.lat, target.lon, kRadius);

  // The long way is longer, and by enough to matter: this difference is what
  // makes using straight line distance for the terminal references wrong.
  CHECK(around > direct);
  CHECK(around - direct > 1000.0);

  // The spiral opens with the turn still to fly.
  CHECK(turnRadius >= hac.radius);
}

TEST(TheTurnIsMeasuredTheWayTheVehicleFlies) {
  // Direction on the spiral is easy to get backwards and expensive when it is:
  // the wrong sign returns the complement of the turn, so a quarter turn out
  // reads as three quarters and the predicted range is inflated by the
  // difference. That error is invisible in the numbers and obvious in a picture.
  const HacGeometry hac = geometry();
  const nav::Runway rw = northSouthRunway();
  const Target target = rw.target(0);

  // Place a vehicle exactly a quarter turn before rollout on the right-hand
  // spiral, by construction in the runway frame.
  const double centreX = -hac.finalDistance;
  const double centreY = hac.radius;
  const double theta = -0.5 * kPi - 0.5 * kPi;
  const double radius = hac.radius + hac.radiusGain * (0.5 * kPi);
  const double x = centreX + radius * std::cos(theta);
  const double y = centreY + radius * std::sin(theta);

  // Back to a position: x is along the landing heading, y to the right.
  double lat = 0.0, lon = 0.0;
  nav::destination(target.lat, target.lon, target.heading, x, kRadius, lat, lon);
  double lat2 = lat, lon2 = lon;
  nav::destination(lat, lon, target.heading + 0.5 * kPi, y, kRadius, lat2, lon2);

  double turnAngle = 0.0, turnRadius = 0.0;
  groundTrackRange(target, 1, hac, lat2, lon2, kRadius, turnAngle, turnRadius);

  CHECK_NEAR(turnAngle, 0.5 * kPi, 0.08);
  CHECK(turnAngle < kPi);
}

TEST(MoreTurnToFlyMeansMoreRangeToFly) {
  // The same statement as the direction test, without the trigonometry: a
  // vehicle further around the spiral has further to go. With the direction
  // inverted this relationship reverses, so it pins the sign from the other
  // side.
  const HacGeometry hac = geometry();
  const nav::Runway rw = northSouthRunway();
  const Target target = rw.target(0);

  double lastRange = 0.0;
  double lastTurn = 0.0;
  for (double quarter = 1.0; quarter <= 3.0; quarter += 1.0) {
    const double theta = -0.5 * kPi - quarter * 0.5 * kPi;
    const double radius = hac.radius + hac.radiusGain * (quarter * 0.5 * kPi);
    const double x = -hac.finalDistance + radius * std::cos(theta);
    const double y = hac.radius + radius * std::sin(theta);

    double lat = 0.0, lon = 0.0, lat2 = 0.0, lon2 = 0.0;
    nav::destination(target.lat, target.lon, target.heading, x, kRadius, lat, lon);
    nav::destination(lat, lon, target.heading + 0.5 * kPi, y, kRadius, lat2, lon2);

    double turn = 0.0, turnRadius = 0.0;
    const double range =
        groundTrackRange(target, 1, hac, lat2, lon2, kRadius, turn, turnRadius);

    if (quarter > 1.0) {
      CHECK(turn > lastTurn);
      CHECK(range > lastRange);
    }
    lastTurn = turn;
    lastRange = range;
  }
}

// A named runway end is a PREFERENCE, not a restriction.
//
// The pilot who writes "33" has chosen a direction. They have not chosen which
// side of the alignment cone to fly, and they have not chosen to crash rather
// than land the other way round. Both halves of that were got wrong at once on
// the Habana deorbit of 2026-08-28: pinning the end switched the whole
// selection off, the one approach left was the shortest of the four, and the
// vehicle arrived with 29.4 km of surplus energy it had nowhere to spend.
TEST(ANamedEndIsPreferredWhileItCanBeFlown) {
  const ApproachSelector selector = makeSelector();
  const nav::Runway runway = northSouthRunway();
  const nav::NoWind calm;

  // Comfortably placed, so both ends are flyable and the preference decides.
  const VehicleState state = approaching(60000.0, 0.0, 22000.0, 250.0);

  std::vector<ApproachOption> all;
  const ApproachOption free = selector.select(runway, state, calm, &all);
  CHECK(all.size() == 4);

  for (int end = 0; end < 2; ++end) {
    std::vector<ApproachOption> options;
    const ApproachOption chosen = selector.select(runway, state, calm, &options, end);
    // All four are still evaluated - the preference chooses among them, it does
    // not decide which ones get looked at.
    CHECK(options.size() == 4);
    // And the named end is the one flown, whether or not it was the cheapest.
    bool endIsFlyable = false;
    for (const ApproachOption &o : options) {
      if (o.runwayEnd == end && o.feasible) endIsFlyable = true;
    }
    if (endIsFlyable) CHECK(chosen.runwayEnd == end);
  }

  // The free choice is still whatever it always was.
  CHECK(free.runwayEnd == 0 || free.runwayEnd == 1);
}

// And it yields entirely when the named end offers nothing flyable. Landing the
// other way round is a disappointment; not landing is not.
TEST(ANamedEndYieldsRatherThanRefuseToLand) {
  const ApproachSelector selector = makeSelector();
  const nav::Runway runway = northSouthRunway();
  const nav::NoWind calm;

  // Far south and low: reaching the northern threshold means flying past the
  // field and turning back, which this vehicle has not the height for.
  const VehicleState state = approaching(70000.0, 0.0, 9000.0, 200.0);

  std::vector<ApproachOption> options;
  const ApproachOption chosen = selector.select(runway, state, calm, &options, 1);
  CHECK(options.size() == 4);

  bool preferredFlyable = false, anyFlyable = false;
  for (const ApproachOption &o : options) {
    if (o.feasible) anyFlyable = true;
    if (o.runwayEnd == 1 && o.feasible) preferredFlyable = true;
  }

  if (anyFlyable && !preferredFlyable) {
    // The instruction gave way, and what came back is flyable.
    CHECK(chosen.feasible);
    CHECK(chosen.runwayEnd == 0);
  }
}

// The entry's reach, which is a harder constraint than the terminal's opinion.
//
// An approach the vehicle cannot be flown to is not a candidate, whatever the
// terminal phase would think of it on arrival. These check that the mask really
// is a constraint and not another term in the score.

TEST(AnApproachOutOfReachIsNotChosenEvenWhenItIsCheapest) {
  const ApproachSelector selector = makeSelector();
  const nav::Runway runway = northSouthRunway();
  const nav::NoWind calm;
  const VehicleState state = approaching(60000.0, 0.0, 22000.0, 250.0);

  const ApproachOption free = selector.select(runway, state, calm);
  CHECK(free.target.valid);

  bool reach[4] = {true, true, true, true};
  reach[ApproachSelector::optionIndex(free.runwayEnd, free.hacSide)] = false;

  std::vector<ApproachOption> options;
  const ApproachOption limited = selector.select(runway, state, calm, &options, -1, reach);
  CHECK(limited.target.valid);
  // All four are still evaluated and reported; only the choice is restricted.
  CHECK(options.size() == 4);
  CHECK(!(limited.runwayEnd == free.runwayEnd && limited.hacSide == free.hacSide));
}

TEST(TheReachMaskIsCarriedOnEveryOption) {
  const ApproachSelector selector = makeSelector();
  const nav::Runway runway = northSouthRunway();
  const nav::NoWind calm;
  const VehicleState state = approaching(60000.0, 0.0, 22000.0, 250.0);

  bool reach[4] = {true, false, true, false};
  std::vector<ApproachOption> options;
  selector.select(runway, state, calm, &options, -1, reach);
  CHECK(options.size() == 4);
  for (const ApproachOption &o : options) {
    CHECK(o.reachable == reach[ApproachSelector::optionIndex(o.runwayEnd, o.hacSide)]);
  }
}

// With nothing left in reach the selector still names the cheapest, because a
// report of "no approach at all" helps nobody in the air.
TEST(NothingInReachStillNamesTheCheapest) {
  const ApproachSelector selector = makeSelector();
  const nav::Runway runway = northSouthRunway();
  const nav::NoWind calm;
  const VehicleState state = approaching(60000.0, 0.0, 22000.0, 250.0);

  const ApproachOption free = selector.select(runway, state, calm);
  const bool none[4] = {false, false, false, false};
  const ApproachOption forced = selector.select(runway, state, calm, nullptr, -1, none);

  CHECK(forced.target.valid);
  CHECK(forced.runwayEnd == free.runwayEnd);
  CHECK(forced.hacSide == free.hacSide);
}

// Reach outranks feasibility, and it has to: the terminal phase's judgement is
// about what it will arrive with, and it never arrives at all if the entry
// cannot deliver the vehicle there.
TEST(ReachOutranksFeasibility) {
  const ApproachSelector selector = makeSelector();
  const nav::Runway runway = northSouthRunway();
  const nav::NoWind calm;

  // Short of energy, so some approaches are rejected on their own merits.
  const VehicleState state = approaching(60000.0, 0.0, 6000.0, 150.0);

  std::vector<ApproachOption> all;
  selector.select(runway, state, calm, &all);

  int feasibleIndex = -1;
  int rejectedIndex = -1;
  for (const ApproachOption &o : all) {
    const int i = ApproachSelector::optionIndex(o.runwayEnd, o.hacSide);
    if (o.feasible && feasibleIndex < 0) feasibleIndex = i;
    if (!o.feasible && rejectedIndex < 0) rejectedIndex = i;
  }
  // The situation only tests anything if it produced one of each.
  if (feasibleIndex < 0 || rejectedIndex < 0) return;

  // The flyable one is out of reach, the rejected one is not. Reach wins.
  bool reach[4] = {false, false, false, false};
  reach[rejectedIndex] = true;
  const ApproachOption chosen = selector.select(runway, state, calm, nullptr, -1, reach);
  CHECK(ApproachSelector::optionIndex(chosen.runwayEnd, chosen.hacSide) == rejectedIndex);
}

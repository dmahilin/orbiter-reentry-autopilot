// The TAEM route planner, pinned to the geometry the project owner reviewed.
//
// The design is doc/taem-route-plan.md and the drawings were approved on
// 2026-08-31 before any of this was written: arc, tangent, cone or direct
// join, then the glide slope. The route the C++ produces has to be the route in
// those pictures, so the properties they show are the tests.
//
// These are property tests rather than a table of coordinates on purpose. What
// was agreed is a construction - tangency, continuity of heading, an exit that
// points at the runway, a family with no seam in it, a selection that moves
// with energy - and a table of numbers would pin an implementation instead.

#include <cmath>
#include <ctime>
#include <fstream>
#include <string>
#include <vector>

#include "TestFramework.h"
#include "deorb/core/GuidanceParams.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/core/nav/Nav.h"
#include "deorb/core/nav/Runway.h"
#include "deorb/core/plan/CircleTangent.h"
#include "deorb/core/plan/RouteBuilder.h"
#include "deorb/core/terminal/HacGeometry.h"
#include "deorb/core/terminal/TaemTerminal.h"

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

nav::Runway slf() {
  nav::Runway r;
  r.valid = true;
  r.elevation = 0.0;
  r.length = 5131.0;
  r.width = 91.0;
  r.baseName = "Cape Canaveral";
  r.end[0].lat = 28.59472 * kDeg;
  r.end[0].lon = -80.68115 * kDeg;
  r.end[1].lat = 28.63473 * kDeg;
  r.end[1].lon = -80.70734 * kDeg;
  r.end[0].heading = nav::wrapTwoPi(
      nav::greatCircleBearing(r.end[0].lat, r.end[0].lon, r.end[1].lat, r.end[1].lon));
  r.end[1].heading = nav::wrapTwoPi(
      nav::greatCircleBearing(r.end[1].lat, r.end[1].lon, r.end[0].lat, r.end[0].lon));
  return r;
}

terminal::HacGeometry hacFor(const VehicleProfile &profile, const PlanetModel &planet) {
  terminal::TaemTerminal taem;
  std::string error;
  const bool ok = taem.configure(profile, planet, error);
  CHECK(ok);
  return taem.hacGeometry();
}

plan::RouteBuilder builder() {
  const VehicleProfile profile = deltaGlider();
  const PlanetModel planet = earth();
  plan::RouteBuilder b;
  b.configure(profile, planet, profile.guidance, hacFor(profile, planet), slf());
  CHECK(b.ready());
  return b;
}

// A place on the extended centreline of end 0, a stated distance out, pointing
// at the runway. This is the state the old leg machinery mishandled - sixteen
// kilometres out, half a kilometre off the axis, two and a half degrees of
// heading error - and it is where a route should be nearly nothing.
void onCentreline(double outMetres, double &lat, double &lon, double &heading) {
  const nav::Runway r = slf();
  const double landing = r.end[0].heading;
  nav::destination(r.end[0].lat, r.end[0].lon, nav::wrapTwoPi(landing + kPi), outMetres,
                   kRadius, lat, lon);
  heading = landing;
}

// Altitude above the mean radius carrying a stated energy height over the
// runway, at a stated speed.
//
// It used to return kRadius + that, contradicting its own name, and every test
// in this file therefore handed RouteBuilder a radius where it takes Orbiter's
// GetAltitude. The builder read it as a radius too, so the suite was green
// while the planner subtracted the size of the planet from its energy in
// flight. Both sides corrected together on 2026-09-01.
double altitudeFor(double energyHeight, double speed) {
  const double g = 3.986004418e14 / (kRadius * kRadius);
  return energyHeight - speed * speed / (2.0 * g);
}

// Every property the drawings show, checked on one route.
void checkGeometry(const plan::Route &r) {
  CHECK(r.valid);
  // Four legs since 2026-09-01: the final straight is a leg, so the tracker
  // has real geometry between the join and the threshold.
  CHECK(r.legs.size() == 4);
  CHECK(r.legs.back().kind == plan::RouteLeg::Kind::Line);
  CHECK_NEAR(r.legs.back().length, r.joinDistance, 1.0);

  for (std::size_t i = 0; i < r.legs.size(); ++i) {
    const plan::RouteLeg &leg = r.legs[i];
    CHECK(leg.length >= 0.0);

    if (leg.kind == plan::RouteLeg::Kind::Arc) {
      // On the circle at both ends, or it is not an arc of it.
      const double r0 = std::hypot(leg.startX - leg.centreX, leg.startY - leg.centreY);
      const double r1 = std::hypot(leg.endX - leg.centreX, leg.endY - leg.centreY);
      CHECK_NEAR(r0, leg.radius, 1e-6 * leg.radius + 1e-6);
      CHECK_NEAR(r1, leg.radius, 1e-6 * leg.radius + 1e-6);
    }

    // Continuous in POSITION at every joint. A route with a gap in it is not a
    // path, and the old machinery's legs were joined by conditions rather than
    // by geometry, which is how a vehicle came to be commanded onto a circle it
    // was not on.
    if (i > 0) {
      const plan::RouteLeg &prev = r.legs[i - 1];
      CHECK_NEAR(leg.startX, prev.endX, 1e-6);
      CHECK_NEAR(leg.startY, prev.endY, 1e-6);
    }
  }

  // Continuous in HEADING at every joint, which is the property that makes the
  // route flyable without a discontinuity in bank.
  for (std::size_t i = 1; i < r.legs.size(); ++i) {
    const plan::RouteLeg &a = r.legs[i - 1];
    const plan::RouteLeg &b = r.legs[i];
    if (a.length < 1.0 || b.length < 1.0) continue;

    double ax = 0.0, ay = 0.0, bx = 0.0, by = 0.0;
    if (a.kind == plan::RouteLeg::Kind::Arc) {
      plan::circleHeadingAt({a.centreX, a.centreY, a.radius, a.direction}, a.endX, a.endY, ax,
                            ay);
    } else {
      const double n = std::hypot(a.endX - a.startX, a.endY - a.startY);
      ax = (a.endX - a.startX) / n;
      ay = (a.endY - a.startY) / n;
    }
    if (b.kind == plan::RouteLeg::Kind::Arc) {
      plan::circleHeadingAt({b.centreX, b.centreY, b.radius, b.direction}, b.startX, b.startY,
                            bx, by);
    } else {
      const double n = std::hypot(b.endX - b.startX, b.endY - b.startY);
      bx = (b.endX - b.startX) / n;
      by = (b.endY - b.startY) / n;
    }
    CHECK(ax * bx + ay * by > 0.999);
  }
}

}  // namespace

TEST(TheSeamIsTheOneNumberEverythingElseFollowsFrom) {
  const plan::RouteBuilder b = builder();
  const terminal::HacGeometry hac = hacFor(deltaGlider(), earth());

  // The seam speed rises with the join distance, because the slope is higher
  // there and the slope holds a dynamic pressure rather than a speed.
  const double vLow = b.seamSpeed(6500.0);
  const double vHigh = b.seamSpeed(hac.finalDistance);
  CHECK(vHigh > vLow);
  CHECK(vLow > 100.0);
  CHECK(vHigh < 400.0);

  // And the radius follows the seam speed at the nominal bank, which is the
  // whole of the derived geometry. Checked against the definition rather than
  // against a remembered number, so moving the final length moves both together
  // and this test still passes - which is the point of deriving it.
  const double g = 3.986004418e14 / (kRadius * kRadius);
  const double expected = vHigh * vHigh / (g * std::tan(30.0 * kDeg));
  CHECK_NEAR(b.joinRadius(hac.finalDistance), expected, 1.0);

  // A tighter circle low down, which is what makes the direct join cheap.
  CHECK(b.joinRadius(6500.0) < b.joinRadius(hac.finalDistance));
}

TEST(EveryCandidateIsAPathAndNotACollectionOfPieces) {
  const plan::RouteBuilder b = builder();
  double lat = 0.0, lon = 0.0, heading = 0.0;
  onCentreline(60000.0, lat, lon, heading);

  const std::vector<plan::Route> all =
      b.candidates(lat, lon, heading + 40.0 * kDeg, 300.0, altitudeFor(18000.0, 300.0));
  CHECK(!all.empty());
  for (const plan::Route &r : all) checkGeometry(r);
}

TEST(EveryRouteLeavesItsLastTurnPointingAtTheRunway) {
  const plan::RouteBuilder b = builder();
  const nav::Runway r = slf();
  double lat = 0.0, lon = 0.0, heading = 0.0;
  onCentreline(70000.0, lat, lon, heading);

  const std::vector<plan::Route> all =
      b.candidates(lat, lon, heading - 60.0 * kDeg, 320.0, altitudeFor(20000.0, 320.0));
  CHECK(!all.empty());

  for (const plan::Route &route : all) {
    // The last leg is the final straight now; its own direction IS the exit
    // heading of the last turn, since the two meet at the join point.
    const plan::RouteLeg &last = route.legs.back();
    CHECK(last.kind == plan::RouteLeg::Kind::Line);
    const double len = std::hypot(last.endX - last.startX, last.endY - last.startY);
    const double hx = (last.endX - last.startX) / len;
    const double hy = (last.endY - last.startY) / len;

    // The landing direction of the chosen end, in the same plane.
    double tx = 0.0, ty = 0.0, ox = 0.0, oy = 0.0;
    b.toPlane(r.end[route.runwayEnd].lat, r.end[route.runwayEnd].lon, tx, ty);
    b.toPlane(r.end[1 - route.runwayEnd].lat, r.end[1 - route.runwayEnd].lon, ox, oy);
    const double n = std::hypot(ox - tx, oy - ty);
    const double lx = (ox - tx) / n;
    const double ly = (oy - ty) / n;

    // Exiting along the landing direction is what makes the seam seamless in
    // heading; anything else means the vehicle arrives on the axis crossing it.
    CHECK(hx * lx + hy * ly > 0.999);
  }
}

TEST(NoPlannedTurnAsksForMoreBankThanTheVehicleHas) {
  const plan::RouteBuilder b = builder();
  const VehicleProfile profile = deltaGlider();
  const double g = 3.986004418e14 / (kRadius * kRadius);

  double lat = 0.0, lon = 0.0, heading = 0.0;
  onCentreline(80000.0, lat, lon, heading);
  const std::vector<plan::Route> all =
      b.candidates(lat, lon, heading + 90.0 * kDeg, 400.0, altitudeFor(24000.0, 400.0));
  CHECK(!all.empty());

  // Two ceilings, because there are two kinds of arc since 2026-09-04. The
  // turning arcs are planned at the load ceiling - that is what buys a circle
  // small enough to line up with, and at thirty degrees the Atlantis flight got
  // an 18 km circle with the runway 25 km away. The LAST arc, the one that
  // rolls out on the landing straight, keeps the operational limit, because
  // there precision outranks turn rate.
  const double loadBank = std::acos(1.0 / profile.maxLoadFactor);
  for (const plan::Route &route : all) {
    std::size_t lastArc = route.legs.size();
    for (std::size_t i = route.legs.size(); i-- > 0;) {
      if (route.legs[i].kind == plan::RouteLeg::Kind::Arc) {
        lastArc = i;
        break;
      }
    }
    for (std::size_t i = 0; i < route.legs.size(); ++i) {
      const plan::RouteLeg &leg = route.legs[i];
      if (leg.kind != plan::RouteLeg::Kind::Arc) continue;
      const double bank = std::atan2(leg.entrySpeed * leg.entrySpeed, g * leg.radius);
      const double ceiling = (i == lastArc) ? profile.approachBankLimit : loadBank;
      CHECK(bank <= ceiling + 1e-9);
    }
  }
}

TEST(TheFamilyHasNoSeamWhereTheJoinBecomesTheCone) {
  const plan::RouteBuilder b = builder();
  const terminal::HacGeometry hac = hacFor(deltaGlider(), earth());

  // At the top of its travel the join circle IS the cone: same distance, same
  // radius by the same rule. That continuity is why the selection may slide
  // from a direct join to a cone route without meeting a step, and it is the
  // answer to the owner's question about a gap between the two.
  double lat = 0.0, lon = 0.0, heading = 0.0;
  onCentreline(50000.0, lat, lon, heading);
  const std::vector<plan::Route> all =
      b.candidates(lat, lon, heading + 20.0 * kDeg, 280.0, altitudeFor(15000.0, 280.0));

  double longest = 0.0;
  for (const plan::Route &r : all) longest = std::max(longest, r.joinDistance);
  CHECK_NEAR(longest, hac.finalDistance, 1.0);

  // And nothing joins closer than the stabilisation floor.
  double shortest = 1e9;
  for (const plan::Route &r : all) shortest = std::min(shortest, r.joinDistance);
  CHECK(shortest >= 6499.0);
}

TEST(AVehicleAlreadyLinedUpIsNotSentRoundACircle) {
  const plan::RouteBuilder b = builder();

  // Sixteen kilometres out, on the axis, pointing at the runway, with about the
  // energy the slope wants there. This is the state that produced the flight
  // the owner flew on 2026-08-31, in which the old machinery commanded an
  // alignment turn and crossed the axis twice. The route here should be
  // essentially the glide slope and nothing else.
  double lat = 0.0, lon = 0.0, heading = 0.0;
  onCentreline(16000.0, lat, lon, heading);

  const double speed = 170.0;
  const plan::Route r = b.build(lat, lon, heading, speed, altitudeFor(5400.0, speed));
  CHECK(r.valid);
  CHECK(r.admissible);
  checkGeometry(r);

  // The turning part of it - everything before the glide slope - is small. A
  // full circle at this speed would be about nine kilometres of track.
  // It does not turn. Measured on this state: twelve metres of arc in the whole
  // route, the rest a straight run down the axis to the join. The old machinery
  // answered the same question with a full circle, and this is the assertion
  // that says never again.
  double arcs = 0.0;
  for (const plan::RouteLeg &leg : r.legs) {
    if (leg.kind == plan::RouteLeg::Kind::Arc) arcs += leg.length;
  }
  CHECK(arcs < 100.0);

  // And the whole path is barely longer than the distance to the runway: no
  // detour was bought that the energy did not ask for.
  CHECK(r.totalLength < 17000.0);
}

TEST(MoreEnergyBuysALongerRoute) {
  const plan::RouteBuilder b = builder();
  double lat = 0.0, lon = 0.0, heading = 0.0;
  onCentreline(45000.0, lat, lon, heading);
  heading += 30.0 * kDeg;

  const double speed = 300.0;
  const plan::Route low = b.build(lat, lon, heading, speed, altitudeFor(14000.0, speed));
  const plan::Route high = b.build(lat, lon, heading, speed, altitudeFor(22000.0, speed));

  CHECK(low.valid);
  CHECK(high.valid);
  CHECK(low.admissible);
  CHECK(high.admissible);

  // The whole design in one assertion: the route IS the energy device, so more
  // to burn means more track to burn it on.
  CHECK(high.totalLength > low.totalLength);
}

TEST(TheSelectionSitsBelowTheMiddleOfTheBand) {
  const plan::RouteBuilder b = builder();
  double lat = 0.0, lon = 0.0, heading = 0.0;
  onCentreline(45000.0, lat, lon, heading);

  const double speed = 300.0;
  const plan::Route r = b.build(lat, lon, heading + 25.0 * kDeg, speed,
                                altitudeFor(17000.0, speed));
  CHECK(r.valid);
  CHECK(r.admissible);

  // Near the clean end, because the brake absorbs surplus and nothing absorbs
  // deficit - the owner's decision. Not AT the clean end, because then a
  // headwind or a modelling error would put it below the band with no way back.
  CHECK(r.bandPosition >= 0.0);
  CHECK(r.bandPosition < 0.5);
}

TEST(NotEnoughEnergyIsRefusedRatherThanImprovised) {
  const plan::RouteBuilder b = builder();
  double lat = 0.0, lon = 0.0, heading = 0.0;
  onCentreline(90000.0, lat, lon, heading);

  // Ninety kilometres out with the energy of a vehicle a few kilometres up: no
  // route reaches. The planner still answers with a route, because the vehicle
  // has to fly somewhere, but it says the answer is not a plan.
  const double speed = 250.0;
  const plan::Route r = b.build(lat, lon, heading, speed, altitudeFor(6000.0, speed));
  CHECK(!r.admissible);
  CHECK(r.energyAvailable < r.dissipationLeast);
}

TEST(APreferredEndIsHonouredAndTheSideIsStillChosen) {
  const plan::RouteBuilder b = builder();
  double lat = 0.0, lon = 0.0, heading = 0.0;
  onCentreline(55000.0, lat, lon, heading);

  for (int end = 0; end < 2; ++end) {
    const std::vector<plan::Route> all = b.candidates(
        lat, lon, heading + 45.0 * kDeg, 300.0, altitudeFor(18000.0, 300.0), end);
    CHECK(!all.empty());
    bool bothSides = false;
    int firstSide = 0;
    for (const plan::Route &r : all) {
      CHECK(r.runwayEnd == end);
      if (firstSide == 0) firstSide = r.coneSide;
      if (r.coneSide != firstSide) bothSides = true;
    }
    // Naming an end does not name a side, and the side is worth tens of
    // kilometres of track - the rule ApproachSelector and CaptureZone both
    // state, and the one a lost landing was paid for.
    CHECK(bothSides);
  }
}

TEST(TheTangentOfTwoOrientedCirclesRunsTheWayBothAreFlown) {
  // The construction on its own, away from any runway: two unit-ish circles
  // turning the same way have their external tangent, and it is traversed
  // forwards on both.
  const plan::OrientedCircle a{0.0, 0.0, 1000.0, 1};
  const plan::OrientedCircle c{8000.0, 0.0, 1000.0, 1};
  plan::CircleTangent out[2];
  const int n = plan::orientedTangents(a, c, out);
  CHECK(n >= 1);
  for (int i = 0; i < n; ++i) {
    CHECK(out[i].length > 0.0);
    double hx = 0.0, hy = 0.0;
    plan::circleHeadingAt(a, out[i].fromX, out[i].fromY, hx, hy);
    CHECK(hx * out[i].dirX + hy * out[i].dirY > 0.999);
    plan::circleHeadingAt(c, out[i].toX, out[i].toY, hx, hy);
    CHECK(hx * out[i].dirX + hy * out[i].dirY > 0.999);
  }

  // Circles that swallow one another have no tangent at all, and the answer is
  // none rather than a NaN.
  const plan::OrientedCircle big{0.0, 0.0, 5000.0, 1};
  const plan::OrientedCircle inside{100.0, 0.0, 1000.0, -1};
  CHECK(plan::orientedTangents(big, inside, out) == 0);
}


// The owner's question of 2026-08-31: Mach 7, thirty kilometres up, a hundred
// from the runway - do we reach? The answer is no, and the point of the test is
// that the planner now refuses it for the RIGHT reason.
//
// Priced by the glide slope alone this state is refused too, but so is every
// state above about Mach 3, because the slope is the wrong model up there: the
// vehicle carries 257 km of energy height at Mach 7 and the slope prices even a
// 300 km track at 110. Priced against the drag profile's own footprint, the
// refusal says what is actually wrong - a hundred kilometres of ground is far
// less than the shortest track the entry can fly from that speed.
TEST(MachSevenAtThirtyKilometresIsRefusedAgainstTheEntryFootprintNotTheGlideSlope) {
  const plan::RouteBuilder b = builder();
  const double speed = 7.0 * 302.0;  // the speed of sound near 30 km, measured
  const double altitude = 30000.0;

  double shortest = 0.0, longest = 0.0;
  b.entryRangeBand(speed, altitude, shortest, longest);

  // The entry cannot be made to fly less than this much ground from Mach 7,
  // however hard it brakes. A hundred kilometres is not in the running.
  //
  // The number fell from 215 km to 144 km when the terminal interface moved
  // from 700 m/s to Mach 4 on 2026-09-01: the entry now stops higher up, so it
  // has less of the deceleration left to spend on ground track.
  CHECK(shortest > 120000.0);
  CHECK(longest > shortest);

  double lat = 0.0, lon = 0.0, heading = 0.0;
  onCentreline(100000.0, lat, lon, heading);
  const plan::Route r = b.build(lat, lon, heading, speed, altitude);

  CHECK(r.valid);
  CHECK(!r.admissible);
  CHECK(r.pricedAsEntry);
  // Short of the band because the ROUTE is short, not because the energy is
  // large: the vehicle would fly straight over the runway and out the far side.
  CHECK(r.entryLength < r.dissipationLeast);
}

// And the same speed at a distance the entry can actually fly from is accepted,
// which is what makes the refusal above a measurement rather than a wall.
TEST(TheSameSpeedIsFlyableFromWhereTheEntryReallyIs) {
  const plan::RouteBuilder b = builder();
  const double speed = 7.0 * 302.0;
  const double altitude = 51000.0;  // where a flown entry is at Mach 7

  double shortest = 0.0, longest = 0.0;
  b.entryRangeBand(speed, altitude, shortest, longest);

  // Placed in the middle of what the entry can fly, so a route exists.
  double lat = 0.0, lon = 0.0, heading = 0.0;
  onCentreline(0.5 * (shortest + longest), lat, lon, heading);
  const plan::Route r = b.build(lat, lon, heading, speed, altitude);

  CHECK(r.valid);
  CHECK(r.admissible);
  CHECK(r.pricedAsEntry);
  CHECK(r.bandPosition >= 0.0);
  CHECK(r.bandPosition <= 1.0);
}

// The per-cycle re-solve: the discrete choices held, the join free.
//
// The owner's correction of 2026-08-31. A plan computed once at Mach 9 is stale
// long before the cone, but re-choosing the end or the side mid-flight is what
// the old machinery did and why the vehicle swung between plans.
TEST(TheJoinSlidesWithTheEnergyWhileTheDiscreteChoicesAreHeld) {
  const plan::RouteBuilder b = builder();
  double lat = 0.0, lon = 0.0, heading = 0.0;
  onCentreline(45000.0, lat, lon, heading);
  heading += 20.0 * kDeg;

  const double speed = 300.0;
  const plan::Route frozen = b.build(lat, lon, heading, speed, altitudeFor(16000.0, speed));
  CHECK(frozen.valid);
  CHECK(frozen.admissible);

  // More energy than the plan plans for, and the join goes further out to burn
  // it; less, and it comes in. Nothing else about the route changes.
  const plan::Route heavy =
      b.resolveJoin(frozen, lat, lon, heading, speed, altitudeFor(18500.0, speed));
  const plan::Route light =
      b.resolveJoin(frozen, lat, lon, heading, speed, altitudeFor(14000.0, speed));

  CHECK(heavy.runwayEnd == frozen.runwayEnd);
  CHECK(heavy.coneSide == frozen.coneSide);
  CHECK(heavy.firstTurn == frozen.firstTurn);
  CHECK(light.runwayEnd == frozen.runwayEnd);
  CHECK(light.coneSide == frozen.coneSide);
  CHECK(light.firstTurn == frozen.firstTurn);

  CHECK(heavy.totalLength > light.totalLength);
}

TEST(AReSolveThatFindsNothingSaysSoInsteadOfChangingThePlan) {
  const plan::RouteBuilder b = builder();
  double lat = 0.0, lon = 0.0, heading = 0.0;
  onCentreline(45000.0, lat, lon, heading);

  const double speed = 300.0;
  const plan::Route frozen = b.build(lat, lon, heading, speed, altitudeFor(16000.0, speed));
  CHECK(frozen.admissible);

  // Far too little energy for anything on this plan. The route still comes
  // back, because the vehicle has to fly something, but it is marked - and the
  // discrete choices are still the frozen ones, because only a named replan may
  // change those.
  const plan::Route starved =
      b.resolveJoin(frozen, lat, lon, heading, speed, altitudeFor(3000.0, speed));
  CHECK(!starved.admissible);
  CHECK(starved.runwayEnd == frozen.runwayEnd);
  CHECK(starved.coneSide == frozen.coneSide);
  CHECK(starved.firstTurn == frozen.firstTurn);
}


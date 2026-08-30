// The terminal chain, built backwards from wheel stop.
//
// The gate that matters here is the one on approachDetour. TaemTerminal has
// always subtracted a CONSTANT half-circle spiral for every approach alike,
// and the real detour spans tens of kilometres across the four - which is
// exactly the approach choice. These check that the new arithmetic sees that
// spread and that the constant does not.

#include <cmath>
#include <string>

#include "TestFramework.h"
#include "deorb/core/nav/Nav.h"
#include "deorb/core/plan/TerminalChain.h"

using namespace deorb;
using namespace deorb::plan;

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

// The Habana alignment geometry, from Orbiter.log of 2026-08-28: radius
// 6049.2 m, and the radius gain the terminal derives as 0.0684 of it.
terminal::HacGeometry habanaGeometry() {
  terminal::HacGeometry h;
  h.radius = 6049.2;
  h.radiusGain = 0.0684 * 6049.2;
  h.finalDistance = 16100.0;
  h.outerGlideSlope = 20.0 * kDeg;
  h.innerGlideSlope = 1.5 * kDeg;
  h.approachSpeed = 150.0;
  h.steepAim = 2000.0;
  h.touchdownAim = 554.0;
  h.flareEntry = 500.0;
  h.flareStart = 3000.0;
  h.flareEnd = 900.0;
  return h;
}

// A runway running exactly east-west, so an approach from the west lands on
// end 0 and the opposite threshold is 4434 m away - the length of Habana 06.
nav::Runway eastWestRunway() {
  nav::Runway rw;
  rw.valid = true;
  rw.elevation = 0.0;
  rw.length = 4434.0;
  rw.width = 50.0;
  const double half = 0.5 * rw.length;
  nav::destination(0.0, 0.0, 1.5 * kPi, half, kRadius, rw.end[0].lat, rw.end[0].lon);
  nav::destination(0.0, 0.0, 0.5 * kPi, half, kRadius, rw.end[1].lat, rw.end[1].lon);
  return rw;
}

}  // namespace

// Built backwards, the chain must still come out in flown order and strictly
// decreasing in range-to-go, because that is what everything downstream
// assumes when it asks which segment it is in.
TEST(TheTerminalChainIsOrderedAndDecreasing) {
  const TerminalChain c = buildTerminalChain(habanaGeometry(), earth(), 9.40);
  CHECK(c.closed);
  CHECK(c.boundaries.size() >= 5);

  double previous = -1e30;
  bool first = true;
  for (const BoundaryState &b : c.boundaries) {
    if (!first) CHECK(b.rangeToGo > previous);
    previous = b.rangeToGo;
    first = false;
  }

  // Wheel stop and touchdown are past the threshold, so on this datum they are
  // at negative range. That is the datum HacGeometry already uses and the chain
  // adopts it rather than inventing a second one.
  CHECK(c.boundaries.front().milestone == Milestone::WheelStop);
  CHECK(c.boundaries.front().rangeToGo < 0.0);
}

TEST(AnInvalidGeometryRefusesAndSaysSo) {
  terminal::HacGeometry broken;  // all zero
  const TerminalChain c = buildTerminalChain(broken, earth(), 9.40);
  CHECK(!c.closed);
  CHECK(c.refusal.stated);
  CHECK(c.refusal.violated());
  CHECK(std::string(c.refusal.name) == "alignment geometry");
}

// The gate.
//
// The vehicle is placed exactly on the extended centreline, which is the WORST
// case for the alignment turn rather than the best: a vehicle already lined up
// still has to reach a circle tangent to that centreline, go round it, and come
// back out, and from dead ahead that is most of a revolution. The four
// approaches come out at 192, 349, 192 and 350 degrees of turn.
//
// So on this geometry the SIDE of the cone dominates and the end barely
// matters, which is the opposite of what the first version of this test
// assumed. The claim being tested is not about which end is cheaper; it is that
// the detour spans the choice at all.
TEST(TheApproachDetourSpansTheChoiceRatherThanBeingAConstant) {
  const terminal::HacGeometry hac = habanaGeometry();
  const nav::Runway rw = eastWestRunway();

  // Eighty kilometres west of the field, on the centreline.
  double lat = 0.0, lon = 0.0;
  nav::destination(0.0, 0.0, 1.5 * kPi, 80000.0, kRadius, lat, lon);

  double turn[4] = {0.0, 0.0, 0.0, 0.0};
  double detour[4] = {0.0, 0.0, 0.0, 0.0};
  int i = 0;
  for (int end = 0; end < 2; ++end) {
    for (int side = -1; side <= 1; side += 2) {
      detour[i] = approachDetour(rw, end, side, hac, lat, lon, kRadius, turn[i]);
      ++i;
    }
  }

  double lo = detour[0], hi = detour[0];
  for (int k = 1; k < 4; ++k) {
    if (detour[k] < lo) lo = detour[k];
    if (detour[k] > hi) hi = detour[k];
  }

  // Measured: 26884 m to 59653 m, a spread of 32.8 km between the two cone
  // sides of the same runway.
  CHECK(hi - lo > 20000.0);

  // And the constant TaemTerminal::consumedRangeFrom subtracts instead, pi
  // times the mean spiral radius, is BELOW all four - so it under-charges every
  // approach on this geometry, not merely the extreme ones. That is a stronger
  // statement than the one this test was written to make.
  const double meanRadius = hac.radius + 0.5 * kPi * hac.radiusGain;
  const double constantSpiral = kPi * meanRadius;
  CHECK(constantSpiral < lo);
  CHECK(lo - constantSpiral > 5000.0);
}

// Turning further means flying further. A detour that did not grow with the
// turn would mean the arithmetic was not measuring the turn at all.
//
// Compared between the two SIDES of one end, because on this geometry that is
// where the difference lives: 192 degrees against 349.
TEST(MoreTurnMeansMoreDetour) {
  const terminal::HacGeometry hac = habanaGeometry();
  const nav::Runway rw = eastWestRunway();

  double lat = 0.0, lon = 0.0;
  nav::destination(0.0, 0.0, 1.5 * kPi, 80000.0, kRadius, lat, lon);

  double shortTurn = 0.0, longTurn = 0.0;
  const double shortDetour = approachDetour(rw, 0, -1, hac, lat, lon, kRadius, shortTurn);
  const double longDetour = approachDetour(rw, 0, 1, hac, lat, lon, kRadius, longTurn);

  CHECK(longTurn > shortTurn);
  CHECK(longDetour > shortDetour);
}

// The last boundary this chain owns is where the terminal phase TAKES OVER,
// and that is not where the alignment cone meets the centreline.
//
// Before this argument existed the chain placed its corridor entry on
// finalDistance, which describes a vehicle already lined up on the runway. A
// plan built from it therefore had a boundary at 14 km, the entry chain's next
// one at 2091 km, and nothing at all in the 2076 km between - the two chains
// both knew the joining range and neither stated it.
TEST(TheCorridorEntrySitsWhereTheTerminalPhaseTakesOver) {
  const terminal::HacGeometry hac = habanaGeometry();

  // A straight-in approach costs no detour, so the interface is finalDistance
  // and the fallback has to give exactly that.
  const TerminalChain straight = buildTerminalChain(hac, earth(), 9.40);
  CHECK(straight.closed);
  const BoundaryState &straightEntry = straight.boundaries.back();
  CHECK(straightEntry.milestone == Milestone::CorridorEntry);
  CHECK(std::fabs(straightEntry.rangeToGo - hac.finalDistance) < 1.0);

  // An approach that has to fly round the cone takes over further out, by
  // exactly the extra ground track and not by some fraction of it.
  const double detour = 12345.0;
  const TerminalChain around =
      buildTerminalChain(hac, earth(), 9.40, hac.finalDistance + detour);
  CHECK(around.closed);
  const BoundaryState &aroundEntry = around.boundaries.back();
  CHECK(aroundEntry.milestone == Milestone::CorridorEntry);
  CHECK(std::fabs(aroundEntry.rangeToGo - (hac.finalDistance + detour)) < 1.0);

  // Further out on the same glide slope means higher and faster, or the
  // boundary is not on the path the rest of the chain describes.
  CHECK(aroundEntry.height > straightEntry.height);
  CHECK(aroundEntry.speed >= straightEntry.speed);
  CHECK(aroundEntry.energyHeight > straightEntry.energyHeight);

  // Everything the chain owns below the interface is unchanged by it: those
  // boundaries are geometry, not approach.
  CHECK(straight.boundaries.size() == around.boundaries.size());
  for (std::size_t i = 0; i + 1 < straight.boundaries.size(); ++i) {
    CHECK(std::fabs(straight.boundaries[i].rangeToGo - around.boundaries[i].rangeToGo) < 1e-6);
    CHECK(std::fabs(straight.boundaries[i].height - around.boundaries[i].height) < 1e-6);
  }
}

// A caller that asks for an interface inside the final straight is describing
// something the terminal phase cannot do, and the chain holds finalDistance
// rather than producing a plan whose first boundary is behind its second.
TEST(AnInterfaceInsideTheFinalStraightFallsBackToIt) {
  const terminal::HacGeometry hac = habanaGeometry();
  for (const double asked : {0.0, -5000.0, hac.finalDistance * 0.5, hac.flareStart}) {
    const TerminalChain c = buildTerminalChain(hac, earth(), 9.40, asked);
    CHECK(c.closed);
    CHECK(std::fabs(c.boundaries.back().rangeToGo - hac.finalDistance) < 1.0);
  }
}

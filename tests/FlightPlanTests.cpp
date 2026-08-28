// The plan as a value.
//
// Nothing here computes a trajectory. These hold the two properties everything
// built on top will assume: that a plan which has not been built refuses to
// pass for one, and that the chain is ordered in the quantity the whole design
// uses as its independent variable.

#include <string>

#include "TestFramework.h"
#include "deorb/core/plan/FlightPlan.h"

using namespace deorb;
using namespace deorb::plan;

namespace {

BoundaryState boundary(Milestone m, double rangeToGo) {
  BoundaryState b;
  b.milestone = m;
  b.rangeToGo = rangeToGo;
  b.stated = true;
  return b;
}

// A minimal chain in flown order: most range first.
FlightPlan chain() {
  FlightPlan p;
  p.runwayEnd = 0;
  p.hacSide = -1;
  p.boundaries.push_back(boundary(Milestone::EntryInterface, 8200000.0));
  p.boundaries.push_back(boundary(Milestone::BrakingEnd, 400000.0));
  p.boundaries.push_back(boundary(Milestone::CorridorEntry, 176000.0));
  p.boundaries.push_back(boundary(Milestone::SlopeCapture, 16100.0));
  p.boundaries.push_back(boundary(Milestone::Touchdown, 554.0));
  p.boundaries.push_back(boundary(Milestone::WheelStop, 0.0));
  p.closed = true;
  return p;
}

}  // namespace

// A default plan must not pass for one. Everything downstream will ask "is this
// closed" and act on the answer, so the answer for an unbuilt plan has to be no.
TEST(ADefaultPlanIsNotAPlan) {
  const FlightPlan p;
  CHECK(!p.closed);
  CHECK(!p.wellFormed());
  CHECK(p.boundaries.empty());
  CHECK(p.at(Milestone::WheelStop) == nullptr);
  CHECK(p.nextBoundary(100000.0) == nullptr);

  // And it names no approach, which is the other half of not being a plan: the
  // ground track depends on the threshold and the cone side, so a plan without
  // them has no range-to-go to speak of.
  CHECK(p.runwayEnd == -1);
  CHECK(p.hacSide == 0);
}

TEST(TheChainIsMonotoneInRangeToGo) {
  const FlightPlan p = chain();
  CHECK(p.wellFormed());

  double previous = 1e30;
  for (const BoundaryState &b : p.boundaries) {
    CHECK(b.rangeToGo < previous);
    previous = b.rangeToGo;
  }
}

// Two boundaries at the same range is a construction error, not a trajectory:
// it means a segment of zero length and it makes nextBoundary ambiguous.
TEST(BoundariesOutOfOrderAreMalformedRatherThanInfeasible) {
  FlightPlan p = chain();
  p.boundaries[2].rangeToGo = p.boundaries[1].rangeToGo;
  CHECK(!p.wellFormed());

  // And malformed is not the same as infeasible. This plan still claims to be
  // closed, and the two questions must not be confused: one is a bug in the
  // planner, the other is a runway that cannot be reached.
  CHECK(p.closed);
}

TEST(TheNextBoundaryIsTheOneBeingFlownTowards) {
  const FlightPlan p = chain();

  const BoundaryState *b = p.nextBoundary(500000.0);
  CHECK(b && b->milestone == Milestone::BrakingEnd);

  b = p.nextBoundary(20000.0);
  CHECK(b && b->milestone == Milestone::SlopeCapture);

  // Exactly on a boundary counts as that boundary, not the one after it.
  b = p.nextBoundary(16100.0);
  CHECK(b && b->milestone == Milestone::SlopeCapture);

  // Past the end there is nothing left to fly towards.
  CHECK(p.nextBoundary(-1.0) == nullptr);
}

// A milestone this plan does not contain must answer "not present" rather than
// a zeroed boundary. A plan built from a state inside the atmosphere has no
// burn, and a plan that needs no S-turn must not invent one at range zero.
TEST(AMilestoneThePlanDoesNotContainIsAbsentNotZero) {
  const FlightPlan p = chain();
  CHECK(p.at(Milestone::Ignition) == nullptr);
  CHECK(p.at(Milestone::STurnStart) == nullptr);
  CHECK(p.at(Milestone::WheelStop) != nullptr);

  // An unstated boundary in the vector is invisible to every accessor.
  FlightPlan q = p;
  BoundaryState absent;
  absent.milestone = Milestone::STurnStart;
  absent.rangeToGo = 300000.0;
  absent.stated = false;
  q.boundaries.insert(q.boundaries.begin() + 1, absent);
  CHECK(q.at(Milestone::STurnStart) == nullptr);
  CHECK(q.wellFormed());
}

TEST(EveryMilestoneHasAName) {
  for (int i = 0; i < static_cast<int>(Milestone::Count); ++i) {
    const std::string name = milestoneName(static_cast<Milestone>(i));
    CHECK(!name.empty());
    CHECK(name != "NONE");
  }
  CHECK(std::string(milestoneName(Milestone::Count)) == "NONE");
}

#pragma once

#include <vector>

#include "deorb/core/plan/Boundary.h"
#include "deorb/core/plan/CaptureWindow.h"
#include "deorb/core/plan/Constraints.h"

namespace deorb {
namespace plan {

// The whole flight, decided once.
//
// A FlightPlan is a value. It is not a controller, it holds no gains, it does
// not know what the vehicle is doing now, and nothing in it changes after it is
// built. Phases read it; they do not write to it.
//
// The type deliberately mirrors HacGeometry, which is the precedent in this
// project: a struct in its own header owned by neither the party that computes
// it nor the party that flies it, created because two parties had to agree on
// the same numbers and each had been deriving its own. That header carries a
// 9591.6 m disagreement it was built to end. This is the same move at the scale
// of the whole flight.
struct FlightPlan {
  // Which approach this plan is for. A plan without an approach is not a plan:
  // the ground track, and therefore every rangeToGo in it, depends on which
  // threshold and which side of the alignment cone are flown, and those differ
  // by tens of kilometres.
  int runwayEnd = -1;
  int hacSide = 0;

  // Where the entry is required to end: a place inside the capture zone, with
  // the height band that is in the zone there.
  //
  // This is the destination the whole plan is built backwards from, and until
  // it existed the plan had none. The entry chain now ends at aim.window
  // .trackLength rather than at the alignment geometry's own final distance
  // plus whatever detour the vehicle's CURRENT position happened to imply, and
  // the lateral channel has a line to hold rather than a deadband to bounce in.
  //
  // Invalid means no state in the searched ground was in the zone at this
  // speed, which is a refusal with a reason and not a plan.
  CaptureAim aim;

  // In flown order, so boundaries[i].rangeToGo decreases with i.
  std::vector<BoundaryState> boundaries;

  // Where the plan intends to reverse the bank, by velocity.
  //
  // EMPTY whenever there is an aim, which is every plan that closed. The flown
  // lateral law holds a corridor around the line to the aim and takes its
  // reversals from position, so a schedule of speeds is not what it is given
  // and not what it flies. These survive for the no-aim fallback, where the
  // entry chain still solves an excursion because there is no line to hold.
  //
  // The schedule was flown. On the shipped set it improved the short entry from
  // 22.5 km of miss to 1.1 km and turned the long ones from hundreds of
  // kilometres into thousands, by choosing a 1515 km excursion that nothing
  // corrected because nothing was measuring where the vehicle actually was.
  std::vector<double> reversalSpeeds;

  // Which way the schedule banks before its first reversal, +1 or -1. Same
  // scope as the speeds above: the fallback only.
  int reversalFirstSign = 1;

  // True when the chain closes: every segment can be flown from the arrival
  // state of the one before it, inside the corridor, with no concession spent.
  //
  // A plan that does not close is still returned rather than discarded, because
  // the reason is the useful part. refusal names the constraint that stopped it
  // and by how much, and blockedAt says where.
  bool closed = false;
  Margin refusal;
  Milestone blockedAt = Milestone::Count;

  // The boundary for a milestone, or nullptr when this plan does not contain
  // it - a plan built from a state inside the atmosphere has no burn, and a
  // plan that needs no S-turn does not invent one.
  const BoundaryState *at(Milestone m) const;

  // The segment containing a given range-to-go: the boundary the vehicle is
  // flying TOWARDS. Returns nullptr past the end of the chain.
  const BoundaryState *nextBoundary(double rangeToGo) const;

  // Sanity, not physics: boundaries present, in order, and monotone in
  // rangeToGo. A plan that fails this is malformed rather than infeasible, and
  // the two must not be confused - one is a bug and the other is a runway that
  // cannot be reached.
  bool wellFormed() const;
};

}  // namespace plan
}  // namespace deorb

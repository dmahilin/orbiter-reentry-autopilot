#include "deorb/core/plan/FlightPlan.h"

namespace deorb {
namespace plan {

const char *milestoneName(Milestone m) {
  switch (m) {
    case Milestone::Ignition: return "IGNITION";
    case Milestone::BurnOut: return "BURN OUT";
    case Milestone::EntryInterface: return "ENTRY IFACE";
    case Milestone::BrakingEnd: return "BRAKING END";
    case Milestone::STurnStart: return "S-TURN IN";
    case Milestone::STurnEnd: return "S-TURN OUT";
    case Milestone::CorridorEntry: return "CORRIDOR";
    case Milestone::SlopeCapture: return "SLOPE";
    case Milestone::SlopeTransition: return "SHALLOW";
    case Milestone::Touchdown: return "TOUCHDOWN";
    case Milestone::WheelStop: return "WHEEL STOP";
    case Milestone::Count: break;
  }
  return "NONE";
}

const BoundaryState *FlightPlan::at(Milestone m) const {
  for (const BoundaryState &b : boundaries) {
    if (b.milestone == m && b.stated) return &b;
  }
  return nullptr;
}

const BoundaryState *FlightPlan::nextBoundary(double rangeToGo) const {
  // The chain runs from most range to least, so the boundary being flown
  // towards is the first one at or below the range still to go.
  for (const BoundaryState &b : boundaries) {
    if (!b.stated) continue;
    if (b.rangeToGo <= rangeToGo) return &b;
  }
  return nullptr;
}

bool FlightPlan::wellFormed() const {
  if (boundaries.empty()) return false;

  bool seen = false;
  double previous = 0.0;
  for (const BoundaryState &b : boundaries) {
    if (!b.stated) continue;
    if (b.milestone == Milestone::Count) return false;
    // Strictly decreasing. Two boundaries at the same range would make
    // nextBoundary ambiguous and would mean a segment of zero length, which is
    // a construction error rather than a trajectory.
    if (seen && b.rangeToGo >= previous) return false;
    previous = b.rangeToGo;
    seen = true;
  }
  return seen;
}

}  // namespace plan
}  // namespace deorb

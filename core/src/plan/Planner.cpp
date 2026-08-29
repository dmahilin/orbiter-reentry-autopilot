#include "deorb/core/plan/Planner.h"

#include <cmath>

#include "deorb/core/nav/Nav.h"
#include "deorb/core/plan/EntryChain.h"
#include "deorb/core/plan/TerminalChain.h"

namespace deorb {
namespace plan {

FlightPlan buildFlightPlan(const PlanRequest &request) {
  FlightPlan out;
  out.runwayEnd = request.runwayEnd;
  out.hacSide = request.hacSide;

  if (request.runwayEnd < 0 || request.hacSide == 0 || !request.runway.valid) {
    out.refusal.name = "approach not named";
    out.refusal.units = "";
    out.refusal.stated = true;
    out.refusal.margin = -1.0;
    return out;
  }

  // Backwards: the terminal chain first, because everything before it is sized
  // by what it needs on arrival.
  const TerminalChain terminal = buildTerminalChain(request.hac, request.planet, request.rolloutDecel);
  if (!terminal.closed) {
    out.refusal = terminal.refusal;
    out.blockedAt = Milestone::WheelStop;
    return out;
  }

  // What the terminal phase consumes, for THIS approach: the ground track from
  // the vehicle around the chosen cone, less the part the entry has already
  // been credited with. Measured as the detour plus the straight line to the
  // start of the final segment, so the entry's ruler is the chosen approach's
  // track rather than a constant.
  double turnAngle = 0.0;
  const double detour = approachDetour(request.runway, request.runwayEnd, request.hacSide,
                                       request.hac, request.state.lat, request.state.lon,
                                       request.planet.meanRadius, turnAngle);
  const double terminalRange = request.hac.finalDistance + detour;

  const double vEnd = request.vehicle.guidance.taemVelocity;
  const double radius = request.state.radius > 0.0
                            ? request.state.radius
                            : request.planet.meanRadius + request.state.altitude;

  // The entry segment exists only if the state still has entry to fly. A plan
  // asked for from inside the terminal area is a shorter plan, not a broken
  // one, and the boundaries it shares with a longer one must be identical.
  if (request.state.groundSpeed > vEnd) {
    // The lateral offset the entry has to deliver. Zero asks for none, which is
    // what a plan aiming straight down the extended centreline wants; the
    // schedule cannot yet deliver an arbitrary magnitude, so what it produces is
    // the full reach on the side asked for. Step 10 makes it schedulable.
    const EntryChain entry = buildEntryChain(
        request.reference, request.vehicle, request.state.mass, request.vehicle.entryAoa,
        request.state.mach, request.state.groundSpeed, radius, terminalRange,
        request.crossrangeTarget);
    if (!entry.closed) {
      out.refusal = entry.refusal;
      out.blockedAt = Milestone::EntryInterface;
      return out;
    }
    for (const BoundaryState &b : entry.boundaries) {
      // The corridor entry belongs to the terminal chain as well and would
      // otherwise appear twice at the same range, which wellFormed() rejects
      // and rightly: two boundaries at one range mean a segment of zero length.
      if (b.milestone == Milestone::CorridorEntry) continue;
      out.boundaries.push_back(b);
    }
    out.reversalSpeeds = entry.reversalSpeeds;
  }

  // The terminal chain is derived from wheel stop outwards, so it arrives in
  // the reverse of flown order and is appended backwards. Reversing it here
  // rather than at the source keeps each piece written the way it is easiest to
  // read: the chain the way it is derived, the plan the way it is flown.
  for (std::size_t i = terminal.boundaries.size(); i > 0; --i) {
    out.boundaries.push_back(terminal.boundaries[i - 1]);
  }

  out.closed = out.wellFormed();
  if (!out.closed) {
    out.refusal.name = "chain not ordered";
    out.refusal.stated = true;
    out.refusal.margin = -1.0;
  }
  return out;
}

}  // namespace plan
}  // namespace deorb

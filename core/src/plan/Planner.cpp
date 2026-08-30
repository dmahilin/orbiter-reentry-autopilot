#include "deorb/core/plan/Planner.h"

#include <cmath>

#include "deorb/core/nav/Nav.h"
#include "deorb/core/plan/EntryChain.h"
#include "deorb/core/plan/TerminalChain.h"

namespace deorb {
namespace plan {

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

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
  // The approach is resolved first, because the terminal chain's own interface
  // sits on it: where that phase takes over depends on which of the four
  // approaches it will fly.
  double turnAngle = 0.0;
  const double detour = approachDetour(request.runway, request.runwayEnd, request.hacSide,
                                       request.hac, request.state.lat, request.state.lon,
                                       request.planet.meanRadius, turnAngle);
  const double terminalRange = request.hac.finalDistance + detour;

  const TerminalChain terminal =
      buildTerminalChain(request.hac, request.planet, request.rolloutDecel, terminalRange);
  if (!terminal.closed) {
    out.refusal = terminal.refusal;
    out.blockedAt = Milestone::WheelStop;
    return out;
  }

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
    out.reversalFirstSign = entry.reversalFirstSign;
  }

  // The terminal chain is derived from wheel stop outwards, so it arrives in
  // the reverse of flown order and is appended backwards. Reversing it here
  // rather than at the source keeps each piece written the way it is easiest to
  // read: the chain the way it is derived, the plan the way it is flown.
  for (std::size_t i = terminal.boundaries.size(); i > 0; --i) {
    out.boundaries.push_back(terminal.boundaries[i - 1]);
  }

  // Every boundary gets a POSITION, which is what a trajectory is.
  //
  // Without this the plan states a range, a height, a speed and a lateral
  // offset, and nothing that answers "where should the vehicle be". Four
  // control channels then each regulate their own scalar - drag, height above
  // the glide slope, bank sign, terminal geometry - and no two of them are
  // holding the same trajectory, because there is not one to hold. Measured on
  // the deorbit of 2026-08-30: the vehicle finished 2646 km off the approach
  // plane having never disagreed with any single one of those scalars by much.
  //
  // The construction, and its one assumption stated plainly.
  //
  // The plan is laid out along the ground track it will actually be flown on:
  // from the threshold, back down the runway centreline, round the alignment
  // cone, and then out along the great circle the entry arrives on. Boundaries
  // inside the terminal area sit on that path by their range-to-go. Boundaries
  // above it sit on the same great circle at their own range-to-go, offset
  // sideways by their crossTrack.
  //
  // The assumption is that the entry's ground track is a great circle carrying
  // a lateral offset, rather than the exact curve the reversals produce. It is
  // the same assumption the crossrange integral in the entry chain already
  // makes - it integrates an offset from a reference track, not a position -
  // so this adds no new approximation, it only writes down where that track is.
  {
    const Target threshold = request.runway.target(request.runwayEnd);
    const double radius = request.planet.meanRadius;

    // The approach bearing: the direction the vehicle flies ON final. Walking
    // backwards from the threshold means walking along its reciprocal.
    const double back = nav::wrapTwoPi(threshold.heading + kPi);

    for (BoundaryState &b : out.boundaries) {
      if (b.rangeToGo <= 0.0) {
        // At or past the threshold: on the runway itself.
        nav::destination(threshold.lat, threshold.lon, threshold.heading,
                         -b.rangeToGo, radius, b.lat, b.lon);
        b.heading = threshold.heading;
        b.stated = true;
        continue;
      }

      // Back along the approach by the range still to fly.
      double lat = 0.0;
      double lon = 0.0;
      nav::destination(threshold.lat, threshold.lon, back, b.rangeToGo, radius, lat, lon);

      // Then across it by the lateral offset. Positive crossTrack is to the
      // left of the approach, which is the sign convention the entry chain
      // integrates in.
      if (std::fabs(b.crossTrack) > 1.0) {
        const double across = nav::wrapTwoPi(back + 0.5 * kPi);
        nav::destination(lat, lon, across, b.crossTrack, radius, b.lat, b.lon);
      } else {
        b.lat = lat;
        b.lon = lon;
      }

      // The heading there: towards the next boundary down the chain, which is
      // the direction the vehicle is meant to be pointing when it arrives.
      b.heading = threshold.heading;
      b.stated = true;
    }

    // Now the headings, from each boundary towards the one after it. Done in a
    // second pass because it needs both positions, and the last one keeps the
    // approach bearing because there is nothing after it.
    for (std::size_t i = 0; i + 1 < out.boundaries.size(); ++i) {
      BoundaryState &b = out.boundaries[i];
      const BoundaryState &next = out.boundaries[i + 1];
      b.heading = nav::greatCircleBearing(b.lat, b.lon, next.lat, next.lon);
    }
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

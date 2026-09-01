#include "deorb/core/plan/Planner.h"

#include <cmath>

#include "deorb/core/nav/Nav.h"
#include "deorb/core/plan/CaptureZone.h"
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

  // Where the entry has to END, decided before anything else, because the whole
  // chain is built backwards from it.
  //
  // The capture zone answers it: the place inside the searched ground from
  // which the terminal machinery can land, chosen from where the vehicle is
  // now. Its ground track to the threshold is the range the two chains join at.
  //
  // Before this the join was the alignment geometry's own final distance plus
  // the detour implied by the vehicle's CURRENT position - a number that says
  // where the terminal phase would start if the vehicle flew straight at the
  // runway from wherever it happens to be, which is neither where it will be
  // nor where it should be. It is kept as the fallback for when no aim exists,
  // because a plan built on a wrong join is still better than none while the
  // refusal path is being built out in step 11.
  //
  // Which SIDE of the alignment cone the plan flies comes from the aim and not
  // from the request, and the requested END is honoured wherever the zone can
  // honour it.
  //
  // That split is not new here. ApproachSelector already states it: a pilot who
  // names a runway has named an end and is entitled to keep it, but has not
  // chosen a side, and pinning the side once cost a landing - the vehicle
  // arrived with 29.4 km of surplus it could not spend and went into the ground
  // 10 km short. The side is the terminal phase's only real lever against
  // arriving high.
  //
  // What is new is WHERE the choice is made from. The request's approach was
  // scored from the vehicle's present position, which on a deorbit is ten
  // thousand kilometres away and cannot tell the four apart. The aim's is the
  // cheapest path home from the place the entry actually ends.
  double turnAngle = 0.0;
  const double detour = approachDetour(request.runway, request.runwayEnd, request.hacSide,
                                       request.hac, request.state.lat, request.state.lon,
                                       request.planet.meanRadius, turnAngle);
  double terminalRange = request.hac.finalDistance + detour;

  const double handoverSpeed =
      request.vehicle.guidance.taemMach *
      (request.planet.speedOfSoundSL > 0.0 ? request.planet.speedOfSoundSL : 340.0);
  {
    CaptureZone zone;
    zone.configure(request.vehicle, request.planet, request.hac, request.runway);
    if (zone.ready()) {
      out.aim = zone.bestAim(request.state.lat, request.state.lon, handoverSpeed,
                             request.aimSearchHalfExtent, request.aimSearchCells,
                             request.runwayEnd);
      if (!out.aim.valid) {
        // Nothing in the zone serves the named threshold. Landing the other way
        // round is a disappointment; not landing is not.
        out.aim = zone.bestAim(request.state.lat, request.state.lon, handoverSpeed,
                               request.aimSearchHalfExtent, request.aimSearchCells);
      }
    }
    if (out.aim.valid) {
      terminalRange = out.aim.window.trackLength;
      out.runwayEnd = out.aim.window.runwayEnd;
      out.hacSide = out.aim.window.hacSide;
    }
  }

  const TerminalChain terminal =
      buildTerminalChain(request.hac, request.planet, request.rolloutDecel, terminalRange);
  if (!terminal.closed) {
    out.refusal = terminal.refusal;
    out.blockedAt = Milestone::WheelStop;
    return out;
  }

  const double vEnd = handoverSpeed;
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
    // The lateral corridor goes in, so the chain lays the plan out along the
    // line the flown law will hold rather than along an excursion nothing will
    // fly. Without it the plan and the flight disagree laterally by thousands
    // of kilometres and every plan_dcross recorded against them is noise.
    const EntryChain entry = buildEntryChain(
        request.reference, request.vehicle, request.state.mass, request.vehicle.entryAoa,
        request.state.mach, request.state.groundSpeed, radius, terminalRange,
        request.crossrangeTarget,
        out.aim.valid ? request.vehicle.guidance.lateralCorridor : 0.0);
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
  // The construction, in two pieces, because the flight is in two pieces.
  //
  // BELOW THE AIM the path is the terminal one: back from the threshold along
  // the approach bearing, and boundaries sit on it by their range-to-go. That
  // is a good description of a path that ends on a runway.
  //
  // ABOVE THE AIM the path is the great circle from the vehicle to the aim
  // point, and boundaries sit on it by how much range they have left over and
  // above the aim's own track. This is the correction the aim made possible and
  // that nothing could do before it.
  //
  // What it replaces was the runway centreline extended backwards for the whole
  // length of the entry, with the lateral offset laid across it. Over a hundred
  // kilometres that is a fair description of an approach. Over ten thousand it
  // is a line to somewhere else entirely: on the deorbit planned from the
  // recorded 100 km state it put the entry interface in the South Atlantic at
  // 51.9 S 27.0 W while the vehicle was over the Pacific at 18.2 N 175.2 E.
  // Every plan_dcross recorded against that line was measuring the distance to
  // a fiction.
  //
  // The assumption that remains, stated: the entry's ground track is the great
  // circle to the aim rather than the weave the corridor law flies around it.
  // That is bounded by the corridor half width - 50 km against ranges of
  // thousands - and it is bounded by construction rather than by hope, which is
  // what the solved-excursion version was not.
  {
    const Target threshold = request.runway.target(out.runwayEnd);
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

      // Above the aim, the entry's own line: back from the aim point along the
      // reciprocal of the heading the great circle from the vehicle makes
      // there, by whatever range is left over and above the aim's track.
      if (out.aim.valid && b.rangeToGo > out.aim.window.trackLength) {
        const double fromAim = nav::wrapTwoPi(out.aim.heading + kPi);
        nav::destination(out.aim.lat, out.aim.lon, fromAim,
                         b.rangeToGo - out.aim.window.trackLength, radius, b.lat, b.lon);
        b.heading = out.aim.heading;
        b.stated = true;
        continue;
      }

      // Back along the approach by the range still to fly.
      double lat = 0.0;
      double lon = 0.0;
      nav::destination(threshold.lat, threshold.lon, back, b.rangeToGo, radius, lat, lon);

      // Then across it by the lateral offset. Positive crossTrack is to the
      // left of the approach, which is the sign convention the entry chain
      // integrates in. With a corridor in force the offset is zero and this
      // does nothing, which is correct: the line IS the plan.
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

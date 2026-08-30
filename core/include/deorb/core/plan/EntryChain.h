#pragma once

#include <vector>

#include "deorb/core/Types.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/core/guidance/DragProfile.h"
#include "deorb/core/plan/Boundary.h"
#include "deorb/core/plan/Constraints.h"

namespace deorb {
namespace plan {

// One sample of the entry reference, as a function of velocity.
//
// The entry guidance already computes every one of these numbers and then adds
// them up. rangeIntegral collapses two hundred steps into one scalar and
// footprint's second loop integrates the heading and the lateral offset and
// returns only the magnitude of the last one. Nothing here is new arithmetic;
// what is new is keeping the sequence instead of the sum.
struct EntrySample {
  double speed = 0.0;       // [m/s]
  double height = 0.0;      // above the runway, from the reference profile [m]
  double rangeToGo = 0.0;   // still to fly at this speed [m]
  double drag = 0.0;        // reference drag acceleration [m/s^2]
  double heading = 0.0;     // relative to the initial heading [rad]
  double crossTrack = 0.0;  // signed offset from the initial great circle [m]
  double bankSign = 0.0;    // which way the plan banks here, +1 or -1
};

// The entry segment of the plan.
struct EntryChain {
  std::vector<EntrySample> samples;   // decreasing in speed, so increasing in time
  std::vector<BoundaryState> boundaries;

  // Where the plan reverses the bank. These are the lateral schedule, and the
  // whole reason for keeping the sequence: today they are computed inside
  // footprint, used to produce one crossrange number, and thrown away, while
  // the flown guidance decides its reversals from an azimuth deadband that
  // knows nothing about them.
  std::vector<double> reversalSpeeds;

  // Which way it banks first, +1 or -1.
  int reversalFirstSign = 1;

  bool closed = false;
  Margin refusal;
};

// Builds the entry reference from an interface state down to the terminal
// interface, at a given profile scale.
//
// terminalRange is what the terminal chain says it consumes for the chosen
// approach - the ground track around that cone, not a constant - so the entry's
// own range target is the chosen approach's, which is the thing the flown code
// cannot currently do.
//
// crossrangeTarget is the lateral offset the plan has to work off before the
// terminal interface, signed. It sets when the bank reverses. Passing zero
// gives the symmetric single-reversal schedule footprint already assumes.
//
// lateralCorridor, when positive, says the entry will be flown down a LINE
// inside a corridor of that half width rather than along a solved excursion,
// and the lateral channel then contributes nothing: the plan's ground track is
// the great circle, the heading stays on it, and no reversal speeds come out.
//
// It is not an approximation added for convenience, it is the plan agreeing
// with the law that will fly it. The corridor law weaves inside +-A with a
// bounded heading excursion of sqrt(2A/R), which at A = 50 km and the entry's
// lateral turn radius of about 6250 km is 7.2 degrees and costs 0.3 per cent
// of extra ground track - below the authority the profile scale has to absorb
// it, and far below the 2782 km excursion the solver was producing for a plan
// whose vehicle would then fly nothing of the kind.
//
// The profile is taken BY VALUE and its flight condition is set here, not
// inherited.
//
// machAt and aoaAt follow whatever condition was last latched into the profile,
// so a chain that inherits it evaluates the drag at the vehicle's present Mach
// all the way down the sweep. Measured on the grid worst case before this was
// fixed: the plan reported an entry range of 1894 km where the reference's own
// footprint says 10682, a factor of 5.6. DragProfile::footprint already avoids
// this by copying and re-setting, and this is the same move.
EntryChain buildEntryChain(guidance::DragProfile reference, const VehicleProfile &vehicle,
                           double mass, double entryAoa, double mach, double speed, double radius,
                           double terminalRange, double crossrangeTarget,
                           double lateralCorridor = 0.0,
                           // Forces a reversal pair instead of solving for one.
                           // Zero means solve, which is every flight use. It
                           // exists so the reachable set can be swept and
                           // measured rather than inferred from which targets
                           // the solver happens to succeed at.
                           double forceHigh = 0.0, double forceLow = 0.0);

}  // namespace plan
}  // namespace deorb

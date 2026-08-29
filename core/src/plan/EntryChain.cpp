#include "deorb/core/plan/EntryChain.h"

#include <cmath>

namespace deorb {
namespace plan {

namespace {

// The same number of steps the reference integrator uses. Sharing it is not
// tidiness: the gate on this step is that the chain reproduces the footprint to
// the metre, and a different step count would miss by the difference between
// two trapezoid rules rather than by anything physical.
constexpr int kSteps = 200;

}  // namespace

EntryChain buildEntryChain(guidance::DragProfile reference, const VehicleProfile &vehicle,
                           double mass, double entryAoa, double mach, double speed, double radius,
                           double terminalRange, double crossrangeTarget) {
  EntryChain chain;

  // Set the condition explicitly. Inheriting it is the defect described in the
  // header, and it is silent: the chain still produces a smooth, plausible
  // trajectory, just one belonging to a different vehicle state.
  reference.setFlightCondition(mass, entryAoa, mach > 0.0 ? mach : 20.0,
                               speed > 1.0 ? speed : 1.0);

  const double vEnd = vehicle.guidance.taemVelocity;
  if (speed <= vEnd || radius <= 0.0) {
    chain.refusal.name = "entry interface speed";
    chain.refusal.units = "m/s";
    chain.refusal.value = speed;
    chain.refusal.limit = vEnd;
    chain.refusal.margin = speed - vEnd;
    chain.refusal.stated = true;
    return chain;
  }

  const double bank = vehicle.maxBankAngle;
  const double sinBank = bank > 0.0 ? std::sin(bank) : 0.0;
  const double step = (speed - vEnd) / kSteps;

  // Where the bank reverses.
  //
  // One reversal at the midpoint velocity is the MAXIMUM crossrange schedule,
  // not the zero one, and that is worth stating because it is the opposite of
  // what it looks like. Banking one way and then the other returns the HEADING
  // to zero at the terminal interface while the lateral offset accumulates the
  // whole way and stays - which is exactly why DragProfile::footprint uses this
  // schedule to report the reachable crossrange.
  //
  // So a plan that has to arrive with NO offset cannot do it with one reversal
  // at any velocity: the offset integral never comes back. It needs a second
  // reversal, and that is step 10's problem rather than this one's. What this
  // step owes is the sequence and the number the flown code already computes,
  // and the gate is that the two agree.
  //
  // The sign follows the side asked for. The magnitude is not yet schedulable
  // and the caller gets the full reach, which is honest: an under-delivered
  // plan that says so is better than a scheduled number nobody has flown.
  const double reversalSpeed = 0.5 * (speed + vEnd);
  chain.reversalSpeeds.push_back(reversalSpeed);

  const double firstSign = crossrangeTarget >= 0.0 ? 1.0 : -1.0;

  // Forwards in time, which is backwards in velocity: the samples run from the
  // interface speed down to the terminal velocity.
  chain.samples.reserve(kSteps + 1);
  double heading = 0.0;
  double cross = 0.0;
  double flown = 0.0;
  double previousIntegrand = 0.0;
  for (int i = kSteps; i >= 0; --i) {
    const double v = vEnd + i * step;
    const double d = reference.drag(v, radius);
    const double integrand = (d > 0.0 && v > 0.0) ? v / d : 0.0;
    if (i < kSteps) flown += 0.5 * (previousIntegrand + integrand) * step;
    previousIntegrand = integrand;

    // The accumulation runs from i = kSteps down to 1, exactly as
    // DragProfile::footprint does. Which end of the sweep is skipped is not a
    // detail: shifting it by one step leaves a residual heading at the terminal
    // interface and puts the crossrange out by more than the metre this step is
    // gated on. Measured, by getting it wrong first.
    if (i > 0 && d > 0.0 && v > 0.0) {
      const double ld = reference.liftToDragAt(v);
      const double sign = v > reversalSpeed ? firstSign : -firstSign;
      heading += sign * ld * sinBank * step / v;
      cross += std::sin(heading) * integrand * step;
    }

    EntrySample s;
    s.speed = v;
    s.drag = d;
    s.height = reference.referenceAltitude(v, radius);
    s.heading = heading;
    s.crossTrack = cross;
    s.bankSign = v > reversalSpeed ? firstSign : -firstSign;
    chain.samples.push_back(s);
  }

  // Range to go at each sample: what is left of the entry, plus what the
  // terminal phase will consume for the approach that was chosen. The second
  // term is the whole point - the entry's ruler becomes the chosen approach's
  // ground track rather than a straight line to a threshold.
  const double total = flown;
  double consumed = 0.0;
  previousIntegrand = 0.0;
  for (std::size_t k = 0; k < chain.samples.size(); ++k) {
    const double v = chain.samples[k].speed;
    const double d = chain.samples[k].drag;
    const double integrand = (d > 0.0 && v > 0.0) ? v / d : 0.0;
    if (k > 0) consumed += 0.5 * (previousIntegrand + integrand) * step;
    previousIntegrand = integrand;
    chain.samples[k].rangeToGo = total - consumed + terminalRange;
  }

  // Boundaries. The entry interface is where the chain starts; the end of the
  // high-alpha pass is where the profile's scheduled attitude comes off the
  // entry value; the corridor entry is the terminal interface itself.
  BoundaryState iface;
  iface.milestone = Milestone::EntryInterface;
  iface.speed = speed;
  iface.height = chain.samples.front().height;
  iface.rangeToGo = chain.samples.front().rangeToGo;
  iface.crossTrack = chain.samples.front().crossTrack;
  iface.heading = chain.samples.front().heading;
  iface.stated = true;
  chain.boundaries.push_back(iface);

  const double reversalIndex = (speed - reversalSpeed) / step;
  const std::size_t at = static_cast<std::size_t>(reversalIndex < 0.0 ? 0.0 : reversalIndex);
  if (at < chain.samples.size()) {
    BoundaryState braking;
    braking.milestone = Milestone::BrakingEnd;
    braking.speed = chain.samples[at].speed;
    braking.height = chain.samples[at].height;
    braking.rangeToGo = chain.samples[at].rangeToGo;
    braking.crossTrack = chain.samples[at].crossTrack;
    braking.heading = chain.samples[at].heading;
    braking.stated = true;
    chain.boundaries.push_back(braking);
  }

  BoundaryState corridor;
  corridor.milestone = Milestone::CorridorEntry;
  corridor.speed = vEnd;
  corridor.height = chain.samples.back().height;
  corridor.rangeToGo = chain.samples.back().rangeToGo;
  corridor.crossTrack = chain.samples.back().crossTrack;
  corridor.heading = chain.samples.back().heading;
  corridor.stated = true;
  chain.boundaries.push_back(corridor);

  chain.closed = true;
  return chain;
}

}  // namespace plan
}  // namespace deorb

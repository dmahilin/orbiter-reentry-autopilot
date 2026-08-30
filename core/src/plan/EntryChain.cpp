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

namespace {

// Where the lateral offset and the heading end up, for a given pair of reversal
// speeds, by the same integration the chain itself flies.
//
// Down in velocity from v0 to vEnd, with the bank sign starting at firstSign,
// flipping at high and flipping back at low. Two reversals and not one, because
// one cannot do the job: the heading integral and the offset integral are two
// conditions and a single reversal speed is a single free parameter. The
// comment this replaces said exactly that and left it to this step.
void lateralOutcome(const guidance::DragProfile &reference, double v0, double vEnd,
                    double radius, double sinBank, double firstSign, double high,
                    double low, int steps, double &headingEnd, double &crossEnd,
                    double *peakOut = nullptr) {
  const double step = (v0 - vEnd) / steps;
  double heading = 0.0;
  double cross = 0.0;
  for (int i = steps; i > 0; --i) {
    const double v = vEnd + i * step;
    const double d = reference.drag(v, radius);
    if (!(d > 0.0) || !(v > 0.0)) continue;
    const double integrand = v / d;
    const double sign = v > high ? firstSign : (v > low ? -firstSign : firstSign);
    heading += sign * reference.liftToDragAt(v) * sinBank * step / v;
    cross += std::sin(heading) * integrand * step;
    if (peakOut && std::fabs(cross) > *peakOut) *peakOut = std::fabs(cross);
  }
  headingEnd = heading;
  crossEnd = cross;
}

// The pair of reversal speeds that lands the vehicle on the offset it was asked
// for with its heading back along the approach.
//
// Two conditions, two unknowns, and the first of them nearly has a closed form.
// With the bank magnitude fixed, the heading integral over the three segments is
//
//     psi_end = K ln( v0 v2^2 / (v1^2 vEnd) )
//
// so psi_end is zero at v1 = v2 sqrt(v0/vEnd) exactly, for a constant lift to
// drag ratio. It is not constant, so that is used as the bracket rather than as
// the answer: for each v2 the heading is nulled by bisecting v1 around it, which
// is one dimensional and cannot leave its interval.
//
// The outer search is then also one dimensional, on v2, and the residual is
// monotone in it for a physical reason. As v2 falls to vEnd the third segment
// vanishes and the profile becomes a single reversal that goes one way; as v2
// rises the first segment vanishes and it becomes a single reversal that goes
// the other. The offset therefore sweeps continuously from one extreme to the
// other and crosses whatever lies between them exactly once.
//
// My first attempt did neither of these. It nudged both speeds by a fixed
// fraction of the span and gave up after forty rounds, which never converged on
// any target at all - the plan fell back to the old single reversal at the
// midpoint velocity, 4125 m/s, and arrived at the terminal interface with the
// heading 210.6 degrees round and 3294 km of offset.
//
// Returns false when the offset asked for lies outside what the profile can
// reach. That is an answer and not a failure: the caller states it rather than
// flying towards something unreachable.
bool solveReversals(const guidance::DragProfile &reference, double v0, double vEnd,
                    double radius, double sinBank, double firstSign, double wantCross,
                    int steps, double &high, double &low) {
  const double span = v0 - vEnd;
  if (!(span > 0.0) || !(vEnd > 0.0)) return false;

  // A scan of the rectangle, then a local refinement. Not elegant, and chosen
  // after three cleverer methods failed on this same problem.
  //
  // Bisecting v1 for each v2 to null the heading left the offset discontinuous
  // wherever no null existed, and two different targets came back with the same
  // answer. Taking v1 from the closed form v2 sqrt(v0/vEnd) - exact only for a
  // constant lift to drag ratio - hit the offset but left 59 degrees of
  // heading. Newton on both at once did not converge from any start I gave it:
  // the residuals are in radians and metres, so the Jacobian spans five orders
  // of magnitude, and every step ended on a clamp.
  //
  // The scan cannot fail in any of those ways. It costs 40 x 40 integrations of
  // 200 steps each, which is nothing beside the entry it is planning, and its
  // accuracy is bounded by the refinement rather than by a convergence
  // argument.
  //
  // The two residuals are combined by turning the heading into the crossrange
  // it would go on to produce. A residual heading is not an error in itself -
  // it is an offset the terminal phase will have to take out, at a rate of
  // roughly the remaining range times the angle, and kHeadingRange is that
  // range. This makes the two commensurable, which the Newton attempt never
  // did.
  // Weighted hard, because the heading-null curve through this rectangle is
  // thin and a scan that does not land on it lands nowhere useful. At 100 km
  // per radian the first attempt found a single reachable offset, 296 km, and
  // refused every target away from it; the family actually sweeps continuously
  // from +296 km to -296 km as the second reversal moves, and the scan was
  // simply missing the curve.
  constexpr double kHeadingRange = 2000000.0;  // [m], what a radian of heading costs

  // The excursion on the way is part of the cost, not a free by-product.
  //
  // Without this term the solver takes whichever pair arrives on target, however
  // far it wanders first, and on a 10700 km entry it chose a swing of 1515 km
  // off the great circle. Flown, that was catastrophic: the two long entries in
  // the shipped set went from 161 and 289 km of miss to 1209 and 1794 km, while
  // the short one - too short for the excursion to develop - improved from 22.5
  // km to 1.1 km and landed on the runway.
  //
  // Expressed as a ratio of distances rather than as a bare weight, because a
  // bare weight is unreadable: the first attempt used a quarter, which with an
  // excursion of 1.5e6 m against an arrival error of 1.2e4 m made the excursion
  // term four thousand times the arrival term and the solver stopped finding
  // any solution at all.
  //
  // kExcursionRatio says how many metres of excursion are worth one metre of
  // arrival error. At thirty, the 1515 km swing this solver was choosing counts
  // as about 50 km of miss - enough to be rejected in favour of a tamer pair,
  // not enough to swamp the arrival condition.
  //
  // CANDIDATE. The shape of the term is what matters and is argued for; the
  // thirty is not measured. It errs towards keeping the vehicle near its great
  // circle, which is where its range authority is.
  constexpr double kExcursionRatio = 30.0;
  constexpr double kExcursionWeight = 1.0 / (kExcursionRatio * kExcursionRatio);

  const auto costOf = [&](double v1, double v2, double &h, double &c) {
    double peak = 0.0;
    lateralOutcome(reference, v0, vEnd, radius, sinBank, firstSign, v1, v2, steps, h, c, &peak);
    const double dc = c - wantCross;
    const double dh = h * kHeadingRange;
    const double excess = std::max(peak - std::fabs(wantCross), 0.0);
    return dc * dc + dh * dh + kExcursionWeight * excess * excess;
  };


  const double mean = std::sqrt(v0 * vEnd);
  double bestV1 = 0.5 * (v0 + mean);
  double bestV2 = 0.5 * (vEnd + mean);
  double bestCost = 1e300;
  double bestH = 0.0, bestC = 0.0;

  constexpr int kScan = 140;
  for (int i = 1; i < kScan; ++i) {
    const double v2 = vEnd + (mean - vEnd) * i / kScan;
    for (int j = 1; j < kScan; ++j) {
      const double v1 = v2 + (v0 - v2) * j / kScan;
      double h = 0.0, c = 0.0;
      const double cost = costOf(v1, v2, h, c);
      if (cost < bestCost) {
        bestCost = cost;
        bestV1 = v1;
        bestV2 = v2;
        bestH = h;
        bestC = c;
      }
    }
  }

  // Refine on a shrinking neighbourhood, which is enough for a smooth surface
  // and keeps the pair inside the rectangle by construction.
  double windowV1 = 2.0 * (v0 - mean) / kScan;
  double windowV2 = 2.0 * (mean - vEnd) / kScan;
  for (int round = 0; round < 20; ++round) {
    for (int i = -3; i <= 3; ++i) {
      for (int j = -3; j <= 3; ++j) {
        const double v2 = bestV2 + windowV2 * i / 3.0;
        const double v1 = bestV1 + windowV1 * j / 3.0;
        if (v2 <= vEnd || v2 >= v1 || v1 >= v0) continue;
        double h = 0.0, c = 0.0;
        const double cost = costOf(v1, v2, h, c);
        if (cost < bestCost) {
          bestCost = cost;
          bestV1 = v1;
          bestV2 = v2;
          bestH = h;
          bestC = c;
        }
      }
    }
    windowV1 *= 0.5;
    windowV2 *= 0.5;
  }

  high = bestV1;
  low = bestV2;

  // Reached, or merely the closest the rectangle gets. The caller needs to know
  // which, because a plan that cannot deliver the offset it was asked for is
  // still a plan and the refusal is the useful part.
  return std::fabs(bestC - wantCross) < 20000.0 && std::fabs(bestH) < 0.05;
}

}  // namespace

EntryChain buildEntryChain(guidance::DragProfile reference, const VehicleProfile &vehicle,
                           double mass, double entryAoa, double mach, double speed, double radius,
                           double terminalRange, double crossrangeTarget,
                           double lateralCorridor, double forceHigh, double forceLow) {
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
  // The lateral schedule: TWO reversal speeds, solved so the vehicle arrives on
  // the offset it was asked for with its heading back along the approach.
  //
  // One was what this carried, at the midpoint velocity, and one cannot meet
  // both conditions - the comment above says exactly that and left it here.
  // Measured on the entry of 2026-08-29, flown with the deadband law instead of
  // a schedule: the crossrange swung from +954 km to -932 km, and 575 km of the
  // 615 km undershoot was ground track flown sideways.
  const double firstSign = crossrangeTarget >= 0.0 ? 1.0 : -1.0;
  chain.reversalFirstSign = firstSign >= 0.0 ? 1 : -1;
  double reversalHigh = 0.0;
  double reversalLow = 0.0;
  bool scheduled = false;
  // A corridor means the plan's ground track is the line, and there is no
  // excursion to solve for. See the header: this is the plan agreeing with the
  // law rather than a simplification of it.
  const bool holdALine = lateralCorridor > 0.0;
  if (holdALine) {
    scheduled = false;
  } else if (forceHigh > 0.0 && forceLow > 0.0) {
    reversalHigh = forceHigh;
    reversalLow = forceLow;
    scheduled = true;
  } else {
    scheduled = solveReversals(reference, speed, vEnd, radius, sinBank, firstSign,
                               crossrangeTarget, kSteps, reversalHigh, reversalLow);
  }
  const double reversalSpeed = scheduled ? reversalHigh : 0.5 * (speed + vEnd);
  if (!holdALine) chain.reversalSpeeds.push_back(reversalSpeed);
  if (scheduled) {
    chain.reversalSpeeds.push_back(reversalLow);
  } else if (!holdALine) {
    // No pair inside the rectangle reaches it. Stated rather than approximated:
    // the offset asked for is outside what this profile can fly to, and a plan
    // that says so is worth more than one that aims at it and misses.
    chain.refusal.name = "crossrange";
    chain.refusal.units = "m";
    chain.refusal.stated = true;
    chain.refusal.margin = -std::fabs(crossrangeTarget);
  }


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
    if (!holdALine && i > 0 && d > 0.0 && v > 0.0) {
      const double ld = reference.liftToDragAt(v);
      const double sign = scheduled ? (v > reversalHigh ? firstSign : (v > reversalLow ? -firstSign : firstSign))
                              : (v > reversalSpeed ? firstSign : -firstSign);
      heading += sign * ld * sinBank * step / v;
      cross += std::sin(heading) * integrand * step;
    }

    EntrySample s;
    s.speed = v;
    s.drag = d;
    s.height = reference.referenceAltitude(v, radius);
    s.heading = heading;
    s.crossTrack = cross;
    s.bankSign = holdALine
                     ? 0.0
                     : (scheduled ? (v > reversalHigh ? firstSign
                                                      : (v > reversalLow ? -firstSign : firstSign))
                                  : (v > reversalSpeed ? firstSign : -firstSign));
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

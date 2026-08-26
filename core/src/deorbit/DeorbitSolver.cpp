#include "deorb/core/deorbit/DeorbitSolver.h"

#include <algorithm>
#include <cmath>

#include "deorb/core/nav/Nav.h"

namespace deorb {
namespace deorbit {

namespace {

constexpr double kPi = 3.14159265358979323846;

// Ignition points are searched on a coarse grid and then refined. The grid is
// stated in fractions of the orbital period rather than in seconds, so it does
// not have to be revisited for a different orbit or a different planet.
constexpr int kIgnitionSamples = 180;

// Halvings inside a bracket the sweep has already established. Forty of them
// take an interval of hundreds of metres per second down to far below anything
// that matters.
constexpr int kVelocityIterations = 40;

// Range residual the search is content with. It is a fraction of the acceptance
// window rather than a distance, so it means the same thing on a vehicle with a
// footprint ten times wider.
constexpr double kRangeTolerance = 0.001;

// How finely the burn is swept before a bracket is bisected inside it. The
// sweep only has to be fine enough not to step over both arms of the V at once,
// and the V is hundreds of metres per second wide against an upper end of
// kilometres per second, so a geometric sweep of this many points has margin of
// more than an order of magnitude.
constexpr int kVelocitySamples = 160;

}  // namespace

Solution evaluate(const nav::StateVector &fixedState, const Problem &problem,
                  double timeToIgnition, double deltaV) {
  Solution out;

  const double mu = problem.planet.mu;
  const double meanRadius = problem.planet.meanRadius;
  if (mu <= 0.0 || meanRadius <= 0.0) {
    out.failure = "no planet";
    return out;
  }
  if (!problem.target.valid) {
    out.failure = "no target";
    return out;
  }

  // Everything is done inertially, because a Kepler orbit is only a Kepler
  // orbit in a frame that does not turn. The planet-fixed answer comes back at
  // the end, with the total elapsed time, so the runway is wherever it has
  // actually rotated to by arrival rather than where it was at ignition.
  const nav::StateVector inertial = nav::toInertial(fixedState, problem.planet, 0.0);

  const nav::StateVector atIgnition = nav::propagate(inertial, mu, timeToIgnition);
  const double speed = norm(atIgnition.velocity);
  if (speed <= 0.0) {
    out.failure = "no velocity";
    return out;
  }

  // Retrograde, which is what a deorbit burn is. Lowering perigee is the whole
  // manoeuvre; the plane is left alone deliberately, because the entry guidance
  // has crossrange of its own and spending propellant to null a plane error the
  // entry can absorb is spending it for nothing.
  nav::StateVector afterBurn = atIgnition;
  afterBurn.velocity = atIgnition.velocity - atIgnition.velocity * (deltaV / speed);

  const nav::OrbitalElements elements = nav::elementsFromState(afterBurn, mu);
  const double entryRadius = meanRadius + problem.entryAltitude;

  double entryAnomaly = 0.0;
  if (!nav::trueAnomalyAtRadius(elements, entryRadius, true, entryAnomaly)) {
    // The burn was not enough to bring perigee below the interface, so the
    // vehicle never gets there. That is the honest failure and the search reads
    // it as "burn harder".
    out.failure = "does not reach the entry interface";
    return out;
  }

  const double coast = nav::timeOfFlight(elements, elements.trueAnomaly, entryAnomaly, mu);
  if (coast < 0.0) {
    out.failure = "entry interface is behind the burn";
    return out;
  }

  nav::OrbitalElements atEntry = elements;
  atEntry.trueAnomaly = entryAnomaly;
  const nav::StateVector entryInertial = nav::stateFromElements(atEntry, mu);

  const double elapsed = timeToIgnition + coast;
  const nav::StateVector entryFixed = nav::toFixed(entryInertial, problem.planet, elapsed);

  double lat = 0.0, lon = 0.0, radius = 0.0;
  nav::cartesianToSpherical(entryFixed.position, lat, lon, &radius);

  double groundSpeed = 0.0, fpa = 0.0, heading = 0.0;
  nav::velocityToFlightPath(lat, lon, entryFixed.velocity, groundSpeed, fpa, heading);

  const double range =
      nav::greatCircleRange(lat, lon, problem.target.lat, problem.target.lon, meanRadius);
  const double bearing =
      nav::greatCircleBearing(lat, lon, problem.target.lat, problem.target.lon);

  out.valid = true;
  out.failure = "";
  out.timeToIgnition = timeToIgnition;
  out.deltaV = deltaV;
  out.timeToEntry = elapsed;
  out.entryLat = lat;
  out.entryLon = lon;
  out.entrySpeed = groundSpeed;
  out.entryFpa = fpa;
  out.entryHeading = heading;
  out.entryRange = range;

  // Signed lateral offset of the site from the track the vehicle will be on at
  // the interface. Positive means the site lies to the right, which is the
  // convention the lateral loop uses, so the two can be compared without a
  // sign to remember.
  const double relative = nav::wrapPi(bearing - heading);
  out.entryCrossrange = range * std::sin(relative);
  out.siteAhead = std::fabs(relative) < 0.5 * kPi;

  // A finite burn is not an impulse. Igniting half a burn duration early puts
  // the midpoint of the real burn where the search assumed the impulse was,
  // which is the standard correction and is exact to first order.
  if (problem.burnAcceleration > 0.0) {
    out.burnDuration = deltaV / problem.burnAcceleration;
    out.timeToIgnition = timeToIgnition - 0.5 * out.burnDuration;
  }

  return out;
}

namespace {

// Solves the retrograde velocity that puts the interface crossing the desired
// ground range short of the site, at a fixed ignition time.
//
// The residual is NOT monotone in the burn, which an earlier version assumed
// and which cost a flight to find out. Sweeping the burn at a fixed ignition
// point traces a V: a small burn descends late and the vehicle overflies the
// runway before it ever reaches the interface, so the range measured from the
// interface back to the site is large; a larger burn brings the crossing
// forward until it lands on the site, and larger still puts it short of the
// site with the site ahead. Both arms of the V pass through the wanted range,
// and only the far arm is flyable, because the entry guidance has no way to
// fly backwards to a runway it has already passed.
//
// So the bracket is found by sweeping rather than assumed, and only crossings
// with the site ahead are taken. Within one bracket the range is monotone and
// a bisection is legitimate.
bool solveVelocity(const nav::StateVector &fixed, const Problem &problem, double timeToIgnition,
                   Solution &best) {
  // The propellant load is not a bracket.
  //
  // A DeltaGlider carries something like twenty-five kilometres per second of
  // main-engine delta-v and needs a hundred metres per second of it to deorbit.
  // Handed the tank as its upper end, the search evaluated a burn that leaves
  // no descending ellipse to find an interface crossing on, the evaluation
  // failed, and the bracket collapsed before a single halving: no ignition
  // point in a whole revolution produced an answer.
  //
  // The physical end is the burn that cancels the velocity at the ignition
  // point. Past it the vehicle is travelling backwards and none of what the
  // manoeuvre means still holds.
  const nav::StateVector inertial = nav::toInertial(fixed, problem.planet, 0.0);
  const nav::StateVector atIgnition =
      nav::propagate(inertial, problem.planet.mu, timeToIgnition);
  const double speed = norm(atIgnition.velocity);
  if (speed <= 0.0) return false;

  double hi = problem.maxDeltaV;
  if (hi <= 0.0) return false;
  if (hi > speed) hi = speed;

  // Geometric, because the interesting burns are a few tens to a few hundreds
  // of metres per second against an upper end of several kilometres per second,
  // and a linear sweep would spend nearly all its samples where nothing
  // happens. A geometric one holds its resolution in fractional terms, which is
  // the term the answer is actually sensitive in.
  const double floorDeltaV = std::max(hi / 1.0e5, 1.0e-3);
  const double ratio = std::pow(hi / floorDeltaV, 1.0 / (kVelocitySamples - 1));

  double previousDeltaV = 0.0;
  Solution previous;
  bool havePrevious = false;
  bool found = false;

  for (int i = 0; i < kVelocitySamples; ++i) {
    const double deltaV = floorDeltaV * std::pow(ratio, static_cast<double>(i));
    const Solution at = evaluate(fixed, problem, timeToIgnition, deltaV);

    // Anything the vehicle cannot fly to is not part of any bracket, and
    // neither is a crossing behind the site. Both break the chain, so the
    // previous sample stops being a bracket partner.
    if (!at.valid || !at.siteAhead) {
      havePrevious = false;
      if (at.valid && !best.valid) best = at;
      continue;
    }
    if (!best.valid) best = at;

    if (havePrevious) {
      const double a = previous.entryRange - problem.desiredRange;
      const double b = at.entryRange - problem.desiredRange;
      if ((a <= 0.0 && b >= 0.0) || (a >= 0.0 && b <= 0.0)) {
        // Bracketed, and inside one bracket the range really is monotone, so
        // the halvings below mean what halvings are supposed to mean.
        double lo = previousDeltaV;
        double up = deltaV;
        const double tolerance = kRangeTolerance * std::max(problem.desiredRange, 1.0);
        for (int k = 0; k < kVelocityIterations; ++k) {
          const double mid = 0.5 * (lo + up);
          const Solution mid_at = evaluate(fixed, problem, timeToIgnition, mid);
          if (!mid_at.valid || !mid_at.siteAhead) {
            lo = mid;
            continue;
          }
          best = mid_at;
          if (std::fabs(mid_at.entryRange - problem.desiredRange) < tolerance) return true;
          const double residual = mid_at.entryRange - problem.desiredRange;
          if ((residual < 0.0) == (a < 0.0)) {
            lo = mid;
          } else {
            up = mid;
          }
        }
        found = best.valid;
        break;
      }
    }

    previous = at;
    previousDeltaV = deltaV;
    havePrevious = true;
  }

  // The cheapest burn is the first crossing the sweep meets, because the sweep
  // runs from the smallest burn upwards. Taking the first rather than the best
  // is deliberate: propellant spent on a steeper entry buys nothing the entry
  // guidance wants.
  return found;
}

}  // namespace

Solution solve(const nav::StateVector &fixedState, const Problem &problem,
               std::vector<Sample> *samples) {
  Solution best;
  best.failure = "no ignition point found";

  if (problem.maxDeltaV <= 0.0) {
    best.failure = "no delta-v budget";
    return best;
  }

  const nav::StateVector inertial = nav::toInertial(fixedState, problem.planet, 0.0);
  const nav::OrbitalElements now = nav::elementsFromState(inertial, problem.planet.mu);

  // Search a whole revolution unless told otherwise. Any ignition point repeats
  // after one, so a longer horizon only finds the same answers a period later,
  // and a shorter one can miss the only opportunity there is.
  double horizon = problem.searchHorizon;
  if (horizon <= 0.0) horizon = now.period > 0.0 ? now.period : 6000.0;

  // The sweep starts at the earliest ignition the vehicle can actually make and
  // still covers a whole revolution from there, so shifting the start does not
  // cost any phasing: it moves the window rather than shortening it.
  const double lead = std::max(problem.minLeadTime, 0.0);
  const double step = horizon / kIgnitionSamples;
  double bestCross = 0.0;
  bool haveBest = false;

  for (int i = 0; i <= kIgnitionSamples; ++i) {
    const double t = lead + i * step;
    Solution candidate;
    const bool solved = solveVelocity(fixedState, problem, t, candidate);

    Sample sample;
    sample.timeToIgnition = t;
    sample.solved = solved;
    sample.candidate = candidate;

    if (!solved || !candidate.valid) {
      if (samples) {
        sample.rejected = candidate.valid ? "range out of reach at this ignition point"
                                          : candidate.failure;
        samples->push_back(sample);
      }
      continue;
    }

    // Inside the window the entry guidance published, or it is not a solution
    // at all. This is the whole reason the burn does not have to be clever: the
    // acceptance region is stated in advance by the thing that has to fly it.
    const double cross = std::fabs(candidate.entryCrossrange);
    const char *rejected = "";
    if (candidate.entryRange < problem.minRange) {
      rejected = "range short of the footprint";
    } else if (candidate.entryRange > problem.maxRange) {
      rejected = "range beyond the footprint";
    } else if (problem.maxCrossrange > 0.0 && cross > problem.maxCrossrange) {
      rejected = "crossrange beyond what the entry can fly";
    } else if (candidate.deltaV > problem.maxDeltaV) {
      rejected = "delta-v beyond the budget";
    } else if (problem.steepestEntryFpa < 0.0 &&
               candidate.entryFpa < problem.steepestEntryFpa) {
      rejected = "entry interface too steep";
    } else if (problem.shallowestEntryFpa < 0.0 &&
               candidate.entryFpa > problem.shallowestEntryFpa) {
      rejected = "entry interface too shallow";
    }
    if (samples) {
      sample.rejected = rejected;
      samples->push_back(sample);
    }
    if (rejected[0] != 0) continue;

    // The first one that fits, and no ranking at all.
    //
    // The window is the criterion. It was published by the thing that has to
    // fly the entry, as the statement of what it can fly, and a candidate
    // inside it is not made better by being further inside it. Ranking on top
    // of that invents a preference the design does not have, and the invented
    // preference was expensive: ordering by crossrange bought nine kilometres
    // of lateral margin that was already inside the bound, and paid eleven
    // hundred metres per second of propellant and an interface crossing at
    // seven and a half degrees for it.
    //
    // Earliest, therefore, only because the sweep runs forward in time and
    // there is no reason to keep looking once the answer is in hand.
    if (!haveBest) {
      best = candidate;
      bestCross = cross;
      haveBest = true;
    }
  }

  if (!haveBest) {
    best.valid = false;
    if (best.failure == nullptr || best.failure[0] == '\0') {
      best.failure = "no ignition point reaches the acceptance window";
    }
  }
  return best;
}

}  // namespace deorbit
}  // namespace deorb

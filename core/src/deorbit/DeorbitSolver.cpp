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

// Steps of the pass-energy integral. The integrand is smooth and the answer is
// used against a factor-two margin, so this does not need to be fine.
constexpr int kPassSteps = 1500;

}  // namespace

// The energy a pass removes, per unit mass, along the UNPERTURBED Kepler arc.
//
// dE/dt = -rho(h) v^3 (S CD / 2m), integrated in true anomaly between the
// crossings of the apoapsis-or-200-km bound. First order in the energy removed:
// the real trajectory decelerates as it descends and the arc does not, so the
// model reads HIGH - measured at 1.42 times the flown pass of 2026-08-31
// (8.64e5 J/kg against 6.09e5 from the apogee drop, perigee 88.3 km, apogee
// 400.2 km, forty degrees of attitude throughout). captureMargin covers it.
double passEnergyRemoved(const PlanetModel &planet, double perigeeRadius,
                         double apoapsisRadius, double dragAreaOverMass) {
  if (!(dragAreaOverMass > 0.0) || apoapsisRadius <= perigeeRadius) return 0.0;
  const double a = 0.5 * (perigeeRadius + apoapsisRadius);
  const double e = (apoapsisRadius - perigeeRadius) / (apoapsisRadius + perigeeRadius);
  if (!(e > 1e-9)) return 0.0;
  const double p = a * (1.0 - e * e);
  const double hMom = std::sqrt(planet.mu * p);

  const double rTop = std::min(apoapsisRadius, planet.meanRadius + 200000.0);
  const double cosNuTop = std::clamp((p / rTop - 1.0) / e, -1.0, 1.0);
  const double nuTop = std::acos(cosNuTop);

  double total = 0.0;
  const double dnu = 2.0 * nuTop / kPassSteps;
  for (int i = 0; i < kPassSteps; ++i) {
    const double nu = -nuTop + (i + 0.5) * dnu;
    const double r = p / (1.0 + e * std::cos(nu));
    const double v2 = planet.mu * (2.0 / r - 1.0 / a);
    if (!(v2 > 0.0)) continue;
    const double v = std::sqrt(v2);
    const double dt = r * r / hMom * dnu;
    total += 0.5 * planet.density(r - planet.meanRadius) * v2 * v * dragAreaOverMass * dt;
  }
  return total;
}

// The corridor of perigee depths this orbit may be burned into.
//
// Two walls, both physical. The CAPTURE wall is the shallowest perigee whose
// single pass removes enough energy to bring the apoapsis down to the entry
// interface - with the margin - so the vehicle does not skip back out the way
// the SLF deorbit of 2026-08-31 did from 88.3 km. The LOAD wall is the deepest
// perigee whose peak load factor, at the speed the arc has there, stays inside
// the airframe's limit. Between them is where a burn may aim; the MIDDLE is
// where it does aim, so neither wall is ridden the way targeting the nominal
// range used to ride the shallow one.
Corridor captureCorridor(const Problem &problem, double apoapsisRadius) {
  Corridor out;
  const double R = problem.planet.meanRadius;
  const double mu = problem.planet.mu;
  if (!(problem.dragAreaOverMass > 0.0) || !(problem.aeroAreaOverMass > 0.0) ||
      !(problem.maxLoadFactor > 0.0)) {
    return out;
  }

  // The load wall first: peak dynamic pressure sits at perigee, closed form.
  const auto loadAt = [&](double perigeeAlt) {
    const double rp = R + perigeeAlt;
    const double a = 0.5 * (rp + apoapsisRadius);
    const double v2 = mu * (2.0 / rp - 1.0 / a);
    const double q = 0.5 * problem.planet.density(perigeeAlt) * v2;
    return q * problem.aeroAreaOverMass / 9.80665;
  };
  double lo = 0.0, hi = problem.entryAltitude;
  if (loadAt(hi) > problem.maxLoadFactor) return out;  // even the interface is over
  if (loadAt(lo) > problem.maxLoadFactor) {
    for (int i = 0; i < 48; ++i) {
      const double mid = 0.5 * (lo + hi);
      if (loadAt(mid) > problem.maxLoadFactor) {
        lo = mid;
      } else {
        hi = mid;
      }
    }
  } else {
    hi = 0.0;  // the ground itself is inside the load limit; nothing binds
  }
  out.loadAlt = hi;

  // The capture wall: the energy one pass removes, against what capture needs.
  // Capture means the apoapsis after the pass is at or below the entry
  // interface, so the vehicle is in the entry regime and stays there.
  const auto captured = [&](double perigeeAlt) {
    const double rp = R + perigeeAlt;
    const double after = -mu / (rp + apoapsisRadius);           // post-burn energy
    const double capture = -mu / (rp + R + problem.entryAltitude);
    const double needed = after - capture;
    if (needed <= 0.0) return true;  // already bound below the interface
    const double removed =
        passEnergyRemoved(problem.planet, rp, apoapsisRadius, problem.dragAreaOverMass);
    return removed >= problem.captureMargin * needed;
  };
  lo = out.loadAlt;
  hi = problem.entryAltitude;
  if (captured(hi)) {
    out.captureAlt = hi;
  } else if (!captured(lo)) {
    return out;  // even the load wall does not capture: the corridor is empty
  } else {
    for (int i = 0; i < 48; ++i) {
      const double mid = 0.5 * (lo + hi);
      if (captured(mid)) {
        lo = mid;
      } else {
        hi = mid;
      }
    }
    out.captureAlt = lo;
  }

  out.valid = out.captureAlt > out.loadAlt;
  return out;
}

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
// Solves the retrograde velocity that puts the post-burn osculating perigee at
// a stated altitude. Monotone by construction - a bigger retrograde burn always
// lowers the perigee - so this is a clean bisection with closed-form
// evaluations, unlike the range solve below it.
bool solveVelocityForPerigee(const nav::StateVector &fixed, const Problem &problem,
                             double timeToIgnition, double perigeeAlt, Solution &best) {
  const nav::StateVector inertial = nav::toInertial(fixed, problem.planet, 0.0);
  const nav::StateVector atIgnition =
      nav::propagate(inertial, problem.planet.mu, timeToIgnition);
  const double speed = norm(atIgnition.velocity);
  if (speed <= 0.0) return false;

  const double wanted = problem.planet.meanRadius + perigeeAlt;
  const auto perigeeFor = [&](double deltaV) {
    nav::StateVector afterBurn = atIgnition;
    afterBurn.velocity = atIgnition.velocity - atIgnition.velocity * (deltaV / speed);
    const nav::OrbitalElements el = nav::elementsFromState(afterBurn, problem.planet.mu);
    return el.semiMajorAxis * (1.0 - el.eccentricity);
  };

  double lo = 0.0;
  double hi = std::min(problem.maxDeltaV, speed);
  if (hi <= 0.0) return false;
  if (perigeeFor(hi) > wanted) return false;  // the budget cannot reach this depth
  if (perigeeFor(lo) < wanted) return false;  // already below it; not this manoeuvre

  for (int i = 0; i < kVelocityIterations; ++i) {
    const double mid = 0.5 * (lo + hi);
    if (perigeeFor(mid) > wanted) {
      lo = mid;
    } else {
      hi = mid;
    }
  }

  const Solution at = evaluate(fixed, problem, timeToIgnition, hi);

  // The site must be AHEAD at the interface, and this check must live here just
  // as it lives inside the range sweep - the acceptance block below does not
  // repeat it. Left out, the very first ignition point of the SLF deorbit
  // produced a trajectory that overflew the Cape at 242 km altitude, passing
  // 305 km from the runway, and crossed the interface six thousand kilometres
  // BEYOND it flying away. Every remaining check then passed: the great-circle
  // range, 6041 km, sits inside the footprint because a range has no direction,
  // and the crossrange read 62 km because the sine of a hundred and
  // seventy-nine degrees is nearly zero. The vehicle flew the whole entry
  // faithfully to a runway dead astern and landed seventeen thousand
  // kilometres from it in the southern Indian Ocean.
  if (!at.valid || !at.siteAhead) return false;
  best = at;
  best.perigeeAltitude = perigeeFor(hi) - problem.planet.meanRadius;
  return true;
}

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

  // The capture corridor, computed ONCE for the whole search.
  //
  // The apoapsis of the post-burn orbit is the radius of the burn point, and
  // for the near-circular orbits a deorbit starts from that radius barely moves
  // around the revolution - so the corridor is a property of the orbit, not of
  // the ignition point, and computing it per point would spend two million
  // density lookups inside one frame for the same answer. The one flight where
  // a frame did expensive work in this module cost a 303 second integration
  // step and the vehicle; see the aim-search comment in Autopilot::buildPlan.
  const double hereRadius = norm(inertial.position);
  const Corridor corridor = captureCorridor(problem, hereRadius);
  const bool corridorWanted =
      problem.dragAreaOverMass > 0.0 && problem.aeroAreaOverMass > 0.0 &&
      problem.maxLoadFactor > 0.0;
  if (corridorWanted && !corridor.valid) {
    // The owner's decision of 2026-08-31: an empty corridor REFUSES the burn,
    // with the reason named, rather than flying the nearest wrong thing.
    best.failure = "capture corridor is empty: no perigee both captures in one "
                   "pass and stays inside the load limit";
    return best;
  }
  // The MIDDLE of the corridor, and both alternatives were flown before this
  // settled. The shallow quarter - 79.5 km, a fifth of the corridor below the
  // capture wall - looked attractive on energy grounds: the middle removes
  // thirteen times what capture needs, and range is paid in energy. Flown, the
  // shallow entry was twenty times worse: -2074 km along and +786 km off,
  // against -104 km and -10.7 km from the middle. A shallow pass grazes the
  // thin air for longer, the vehicle porpoises through it, and what the deep
  // dive loses in energy the shallow one loses in CONTROL. The energy argument
  // was real - the middle still lands about a hundred kilometres short - but
  // it is the smaller of the two costs, and the remaining shortfall is its own
  // open item rather than a reason to ride a wall.
  const double targetPerigee =
      corridor.valid ? 0.5 * (corridor.captureAlt + corridor.loadAlt) : 0.0;

  // Search a whole revolution unless told otherwise. Any ignition point repeats
  // after one, so a longer horizon only finds the same answers a period later,
  // and a shorter one can miss the only opportunity there is.
  const double horizon = now.period > 0.0 ? now.period : 6000.0;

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
    // Into the corridor middle when there is a corridor; the old range
    // targeting only for problems without the vehicle's aero data, which are
    // replayed recordings and tests of the range law itself.
    //
    // The difference is the whole redesign. Targeting the nominal range picks
    // the shallowest interface the gates allow, because a long range NEEDS a
    // shallow entry - the SLF deorbit got -0.53 degrees against a guessed
    // -0.5 limit, perigee 88 km, and skipped back out. Targeting the corridor
    // middle picks the perigee for CAPTURE, and the range becomes a check: the
    // entry stretches its profile over a footprint three to one wide, so
    // ignition timing has plenty of room to put the range inside it.
    const bool solved =
        corridor.valid ? solveVelocityForPerigee(fixedState, problem, t, targetPerigee, candidate)
                       : solveVelocity(fixedState, problem, t, candidate);
    if (solved && corridor.valid) {
      candidate.corridorCaptureAlt = corridor.captureAlt;
      candidate.corridorLoadAlt = corridor.loadAlt;
      const double rp = problem.planet.meanRadius + candidate.perigeeAltitude;
      candidate.passEnergyModel =
          passEnergyRemoved(problem.planet, rp, hereRadius, problem.dragAreaOverMass);
      candidate.passEnergyNeeded =
          -problem.planet.mu / (rp + hereRadius) +
          problem.planet.mu / (rp + problem.planet.meanRadius + problem.entryAltitude);
    }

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
    } else if (!corridor.valid && problem.steepestEntryFpa < 0.0 &&
               candidate.entryFpa < problem.steepestEntryFpa) {
      rejected = "entry interface too steep";
    } else if (!corridor.valid && problem.shallowestEntryFpa < 0.0 &&
               candidate.entryFpa > problem.shallowestEntryFpa) {
      rejected = "entry interface too shallow";
    }
    // The interface-angle band is SILENT while the corridor is in force, and
    // that is the point of the corridor rather than an exception to it.
    //
    // Both bounds were proxies for questions the corridor now answers exactly.
    // "Too shallow" stood in for "will it capture", which is the capture wall,
    // computed from the energy a pass actually removes. "Too steep" stood in
    // for "will it overload", which is the load wall, computed from the
    // airframe's own limit. The comment above the two fields says they are
    // guesses wanting a sweep, and leaving a guess in front of the measurement
    // it was standing in for is how it goes on deciding.
    //
    // MEASURED, 2026-08-31: from a 200 km orbit every perigee inside the
    // corridor crosses the interface at about -0.44 degrees, because the
    // ellipse from 200 km to a 75 km perigee simply is that shallow. The -0.5
    // guess rejected all 34 candidates that got that far and the engagement was
    // refused outright - on a trajectory the corridor calls captured with twice
    // the margin.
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
    // Earliest for the RANGE law, best-placed for the CORRIDOR law, and the
    // difference is not a preference, it is what changed underneath.
    //
    // The no-ranking rule was written for a law whose burn size varied with the
    // ignition point, where ranking bought lateral margin with propellant -
    // eleven hundred metres per second of it, once. The corridor law burns the
    // same ninety-odd metres per second at every point, so choosing between
    // them is free, and taking the first was measured to be expensive on
    // 2026-08-31: the earliest passing point sat at 16116 km of range against a
    // nominal of 10889 and 2208 km of crossrange against a bound of 2295 -
    // both edges at once - and the entry it produced landed 224 km short and
    // 213 km off. The interface is priced in what the entry pays for: the
    // crossrange it must weave out, and the stretch away from the scale the
    // profile prefers.
    if (corridor.valid) {
      const double crossScore =
          problem.maxCrossrange > 0.0 ? cross / problem.maxCrossrange : 0.0;
      // Each side of the nominal measured against ITS OWN distance to the
      // edge, because the footprint is not symmetric about the nominal and the
      // two directions do not cost the same.
      //
      // Scored against the whole span, which is what this did, a range miss is
      // divided by a number several times larger than the room that direction
      // actually has. Measured on the Habana deorbit of 2026-08-31: the search
      // aimed at 10652 km, took a point at 8859 - 1793 km short of its own aim -
      // and that scored 1793/14105 = 0.127 against 0.134 for 320 km of
      // crossrange out of a 2383 km bound. So the burn traded away eighteen
      // hundred kilometres of range to save three hundred of crossrange, which
      // is exactly backwards: crossrange is woven out at the cost of a little
      // track, while range short of nominal has to be burned off against the
      // profile ceiling, and that ceiling is a wall. The entry that followed
      // sat on a scale of 1.80 for the whole equilibrium glide with 524 km it
      // could not shed, overflew Habana and came down 108 km past it.
      //
      // Divided by the room on the side it actually went, 1793/(10652-7199) =
      // 0.519, the same miss is four times the crossrange term and the search
      // goes looking for a better ignition point instead.
      const double room = candidate.entryRange < problem.desiredRange
                              ? std::max(problem.desiredRange - problem.minRange, 1.0)
                              : std::max(problem.maxRange - problem.desiredRange, 1.0);
      const double rangeScore =
          std::fabs(candidate.entryRange - problem.desiredRange) / room;
      const double score = crossScore + rangeScore;
      if (!haveBest || score < bestCross) {
        best = candidate;
        bestCross = score;
        haveBest = true;
      }
      continue;
    }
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

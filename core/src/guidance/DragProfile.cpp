#include "deorb/core/guidance/DragProfile.h"

#include <algorithm>
#include <cmath>

#include "deorb/core/nav/Nav.h"

namespace deorb {
namespace guidance {

namespace {

// Numerical derivative step in velocity. Large enough to stay clear of double
// rounding on a quantity of order thousands, small enough that the quadratic
// segments are linear across it.
constexpr double kSpeedEpsilon = 0.5;  // [m/s]

// Below this the reference is meaningless: drag-profile guidance has handed
// over to the terminal phase long before.
constexpr double kMinSpeed = 1.0;  // [m/s]

// Range integration resolution. The reference is smooth, so a few hundred
// steps over a whole entry is ample and costs nothing at guidance rates.
constexpr int kRangeSteps = 200;

// How much of the measured attitude-holding pressure the reference is allowed
// to use. The figure in the profile is where the attitude was LOST, not where
// it is safe, and the drag loop overshoots its reference by about a seventh.
constexpr double kHoldMargin = 0.75;

// Velocity resolution of the entry mass limit. A limit sampled coarsely is a
// limit that is too high somewhere between the samples.
constexpr double kMassStep = 5.0;  // [m/s]

}  // namespace

void DragProfile::configure(const GuidanceParams &params, const PlanetModel &planet,
                            const VehicleProfile &vehicle) {
  params_ = params;
  planet_ = planet;
  vehicle_ = vehicle;
  scale_ = 1.0;
}

double scheduledAoa(const VehicleProfile &vehicle, double taemMach, double mach) {
  if (mach >= vehicle.entryAoaEndMach) return vehicle.entryAoa;
  if (mach <= taemMach || vehicle.entryAoaEndMach <= taemMach) return vehicle.taemAoa;
  const double f = (mach - taemMach) / (vehicle.entryAoaEndMach - taemMach);
  return vehicle.taemAoa + f * (vehicle.entryAoa - vehicle.taemAoa);
}

double DragProfile::machAt(double speed) const {
  const double v = std::max(speed, kMinSpeed);
  const double sound = planet_.speedOfSoundSL > 0.0 ? planet_.speedOfSoundSL : 1.0;

  // With no flight condition there is nothing to anchor to, so fall back to sea
  // level sound speed, which is what the still-air case amounts to anyway.
  if (mach_ <= 0.0 || speed_ <= kMinSpeed) return v / sound;

  // Scale the measured Mach by the speed ratio. That holds the local speed of
  // sound fixed across the prediction, which is wrong by a few per cent over an
  // entry and exactly right at the one point that matters: at the current speed
  // it reproduces the measured Mach, so the reference the vehicle is asked to
  // fly never disagrees with the reference it is scored against.
  return mach_ * v / speed_;
}

double DragProfile::aoaAt(double speed) const {
  if (mass_ <= 0.0) return vehicle_.entryAoa;

  const double sound = planet_.speedOfSoundSL > 0.0 ? planet_.speedOfSoundSL : 1.0;
  const double taemMach = params_.taemVelocity / sound;

  // Anchored to what is actually being flown: the schedule supplies the shape,
  // the measured attitude supplies the offset. If the guidance ever holds an
  // attitude the schedule does not call for, the prediction follows the vehicle
  // rather than arguing with it.
  const double here = scheduledAoa(vehicle_, taemMach, machAt(speed_));
  const double there = scheduledAoa(vehicle_, taemMach, machAt(speed));
  const double aoa = aoa_ + (there - here);

  const double low = std::min(vehicle_.taemAoa, vehicle_.entryAoa);
  const double high = std::max(vehicle_.taemAoa, vehicle_.entryAoa);
  return std::clamp(aoa, low, high);
}

double DragProfile::liftToDragAt(double speed) const {
  // At the attitude the vehicle will be holding when it gets to this speed,
  // not the one it is holding now. Lift to drag moves by a factor of five over
  // an entry and the drag ceiling moves with it, so freezing the current value
  // across a prediction is not a small approximation.
  return vehicle_.aero.liftToDrag(machAt(speed), aoaAt(speed));
}

void DragProfile::setFlightCondition(double mass, double aoa, double mach, double groundSpeed) {
  mass_ = mass;
  aoa_ = aoa;
  mach_ = mach;
  speed_ = groundSpeed;
}

double DragProfile::dynPressureLimitAt(double aoa) const {
  // Two limits, and the one that used to be missing is the one that binds. The
  // structural figure is what the airframe survives. The holding figure is what
  // the pitch effectors can still fly the scheduled attitude against, and for
  // this glider it is sixty times smaller. Without it the reference happily
  // asked for drag that could only be had at a dynamic pressure where the nose
  // will not stay up, and the entry ended with the elevator and the jets both
  // on their stops and the angle of attack down at a quarter of the schedule.
  //
  // The holding limit is stated at the entry attitude, where it is worst, and
  // relaxes towards the structural one as the schedule bleeds the attitude off:
  // less angle of attack, less pitching moment to hold against. Linear between
  // the two attitudes, which is a first cut and is marked as one - the shape of
  // the moment curve between them has not been measured.
  double limit = vehicle_.maxDynPressure;

  // The measured curve, when the profile carries one.
  //
  // It replaces the interpolation below rather than joining it, and the reason
  // is that the interpolation is wrong in the middle. It assumed the limit
  // relaxes as the schedule bleeds the attitude off, from the entry value up to
  // the structural one. Measured over 43852 trimmed samples from three flights
  // the curve does the opposite: it falls to a MINIMUM near twenty degrees,
  // where the wing's lift coefficient peaks and so does the nose-down moment,
  // and it is worst there by a factor of two against the entry attitude. At
  // 22.5 degrees the interpolation allowed 132 kPa against a measured 2054 Pa,
  // which is sixty-four times too permissive, in the exact band the schedule
  // sweeps through on the way from forty degrees to ten. See tools/aoa_limit.py.
  if (!vehicle_.pitchAuthority.empty()) {
    return std::min(limit, kHoldMargin * vehicle_.pitchAuthority.limit(aoa));
  }

  if (vehicle_.holdDynPressure > 0.0 && vehicle_.entryAoa > vehicle_.taemAoa) {
    const double span = vehicle_.entryAoa - vehicle_.taemAoa;
    const double f = std::clamp((aoa - vehicle_.taemAoa) / span, 0.0, 1.0);
    const double holding =
        vehicle_.maxDynPressure + f * (vehicle_.holdDynPressure - vehicle_.maxDynPressure);

    // Three quarters of it, because the figure in the profile is where the
    // attitude was LOST, not where it is safe.
    //
    // Put in at its face value first time round and the entry lost the attitude
    // anyway: the reference sat just under the limit, the drag loop overshot it
    // by fourteen per cent as it always does, and that was enough. The margin
    // has to cover the loop's own overshoot, and fourteen per cent measured is
    // what a quarter comfortably covers.
    //
    // The same run also settled something the model had wrong. The limit was
    // measured at fifty degrees and extrapolated down to forty on the
    // assumption that less attitude means less moment to hold. It does not:
    // forty degrees let go at four and a half thousand pascals, within a few
    // per cent of where fifty did. Two measured points, both near 4775 Pa, and
    // the interpolation between them is nearly flat.
    limit = std::min(limit, kHoldMargin * holding);
  }
  return limit;
}

double DragProfile::reachableAoa(double fromAoa, double toAoa, double dynPressure) const {
  // Lowering the nose is always available: the aerodynamic moment helps in that
  // direction, so a decrease needs no search.
  if (!(toAoa > fromAoa) || dynPressure <= 0.0) return toAoa;

  // A degree at a time. The measured curve is stated every five degrees and is
  // linear between, so a finer step buys nothing and a coarser one can step
  // straight over the trough it exists to find.
  const double step = 1.0 * 3.14159265358979323846 / 180.0;
  double reached = fromAoa;
  for (double a = fromAoa + step; a <= toAoa + 0.5 * step; a += step) {
    const double at = std::min(a, toAoa);
    if (dynPressureLimitAt(at) < dynPressure) return reached;
    reached = at;
  }
  return toAoa;
}

double DragProfile::dragCeiling(double speed) const {
  if (mass_ <= 0.0) return 1e30;

  const double mach = machAt(speed);
  const double aoa = aoaAt(speed);
  const double g0 = planet_.meanRadius > 0.0
                        ? planet_.mu / (planet_.meanRadius * planet_.meanRadius)
                        : 9.81;

  double ceiling = 1e30;

  // Load factor. Bank only rotates the lift vector, so lift is (L/D) times
  // drag whatever the bank angle is, the total aerodynamic acceleration is
  // D sqrt(1 + (L/D)^2), and the drag that reaches the limit follows.
  //
  // This is what binds late in the entry. At Mach 2 the angle of attack has
  // bled off to the terminal value, lift-to-drag is around 4.5, and a drag
  // demand of 1.4 g arrives with 4.3 g of lift attached to it.
  if (vehicle_.maxLoadFactor > 0.0) {
    const double ld = vehicle_.aero.liftToDrag(mach, aoa);
    const double perDrag = std::sqrt(1.0 + ld * ld);
    if (perDrag > 0.0) ceiling = vehicle_.maxLoadFactor * g0 / perDrag;
  }

  // Dynamic pressure, from D = q S Cd / m.
  const double limit = dynPressureLimitAt(aoa);
  if (limit > 0.0 && vehicle_.referenceArea > 0.0) {
    const double cd = vehicle_.aero.drag(mach, aoa);
    const double atLimit = limit * vehicle_.referenceArea * cd / mass_;
    ceiling = std::min(ceiling, atLimit);
  }

  return ceiling;
}

double DragProfile::maxEntryMass(double radius) const {
  // The heaviest the vehicle may enter and still be able to fly the whole
  // entry with its nose where the schedule wants it.
  //
  // A quasi-equilibrium glide needs vertical lift equal to the weight less the
  // centrifugal relief, so q S Cl = m (g - V^2/r), and the dynamic pressure it
  // therefore has to fly at is
  //
  //     q_eq = m (g - V^2/r) / (S Cl)
  //
  // which is proportional to mass and has nothing to do with lift-to-drag. Set
  // that equal to the pressure the pitch effectors can hold the scheduled
  // attitude against and the mass falls out. Taken as the worst point over the
  // entry, because the constraint has to hold all the way down, not on average.
  //
  // Nothing here is chosen. Every term is already in the profile: the holding
  // pressure is measured, the lift coefficient is the vehicle's own table, the
  // attitude is the schedule, and the margin is the one the reference already
  // applies to itself.
  //
  // Why this exists at all: the entry of 2026-08-25 was flown at 21 tonnes
  // against a limit of about 17. At Mach 11 the equilibrium glide asked for
  // 3373 Pa, the effectors let go at 3853, and there was no bank angle that
  // could have prevented it, because at wings level all the lift is already
  // vertical and it still was not enough. The vehicle finished the entry
  // trimmed at fifteen degrees, arrived at the terminal interface with 49 km
  // of surplus energy height, and was destroyed. Mass was the cause and the
  // only cure, and it was nine tonnes of propellant that no part of the flight
  // had any use for.
  if (vehicle_.referenceArea <= 0.0 || radius <= 0.0) return 0.0;

  const double sound = planet_.speedOfSoundSL > 0.0 ? planet_.speedOfSoundSL : 340.0;
  const double taemMach = params_.taemVelocity / sound;
  const double g = nav::gravity(planet_, radius);

  // Deliberately NOT machAt/aoaAt. Those are anchored to the flight condition
  // the vehicle is in right now, and this question is asked in vacuum, before
  // entry, where there is no Mach number and no meaningful attitude. The limit
  // is a property of the vehicle and its schedule and must give the same answer
  // whenever it is asked.
  //
  // The top of the range is circular orbital speed at this radius, which is the
  // fastest anything can arrive at the interface from a closed orbit.
  const double from = planet_.mu > 0.0 ? std::sqrt(planet_.mu / radius) : 8000.0;
  const double to = std::max(params_.taemVelocity, kMinSpeed);
  if (from <= to) return 0.0;

  // Finely, and on a fixed velocity step rather than a fixed number of steps.
  // The attitude schedule has a kink where it starts bleeding off, and the
  // worst point of the whole entry usually sits close to it: sampled at the
  // resolution the range integral uses, the limit came out one part in a
  // thousand optimistic, which is exactly the wrong direction for a limit.
  // This is computed once per flight, so the resolution costs nothing.
  const int steps = std::max(static_cast<int>((from - to) / kMassStep), kRangeSteps);

  double limit = 1e30;
  for (int i = 0; i <= steps; ++i) {
    const double v = from + (to - from) * static_cast<double>(i) / steps;
    const double net = g - v * v / radius;
    if (net <= 0.0) continue;  // still supported by its own speed, nothing binds

    const double mach = v / sound;
    const double aoa = scheduledAoa(vehicle_, taemMach, mach);
    const double cl = vehicle_.aero.lift(mach, aoa);
    if (cl <= 1e-6) continue;

    const double q = dynPressureLimitAt(aoa);
    if (q <= 0.0) continue;

    limit = std::min(limit, q * vehicle_.referenceArea * cl / net);
  }
  return limit >= 1e29 ? 0.0 : limit;
}

void DragProfile::setScale(double scale) {
  if (!std::isfinite(scale)) return;
  scale_ = std::clamp(scale, params_.minProfileScale, params_.maxProfileScale);
}

Phase DragProfile::phaseForVelocity(double speed) const {
  // Below the interface speed the entry is in its LAST phase, not in the
  // terminal one. Which phase comes next is the autopilot's decision, taken by
  // asking handover(), and a reference profile is in no position to make it: it
  // knows a speed and nothing about where the vehicle is or whether anything
  // can be flown from there.
  //
  // This used to return Phase::Taem. Because isEntryPhase(Taem) is false, the
  // autopilot then stopped treating the flight as an entry and began calling
  // the terminal strategy directly - without ever asking handover(), and
  // without terminal_->reset(). It was invisible while handover() fired at the
  // same speed anyway; it became a bypass the moment the handover was gated on
  // the capture zone. Measured on the forty kilometre entry of 2026-08-30: the
  // window shut at t=120.8 s and the vehicle was in TAEM by t=124.8 with
  // handover() answering false the whole way.
  if (speed <= params_.taemVelocity) return Phase::Transition;

  // The phase names describe which constraint is doing the work, which is what
  // they meant in the Shuttle design too. Early on the structural ceiling is
  // far above the equilibrium drag and the profile is free to shape itself
  // against it. As the vehicle slows the equilibrium drag climbs, until holding
  // a glide at all uses up the whole allowance.
  //
  // With no flight condition set there is no ceiling, so report the first
  // phase rather than divide by an infinity.
  const double radius = planet_.meanRadius > 0.0 ? planet_.meanRadius + 60000.0 : 0.0;
  const double ceiling = dragCeiling(speed);
  if (ceiling >= 1e29) return Phase::TemperatureControl;

  const double fraction = equilibriumDrag(speed, radius) / ceiling;
  if (fraction < 0.35) return Phase::TemperatureControl;
  if (fraction < 0.80) return Phase::EquilibriumGlide;
  return Phase::Transition;
}

double DragProfile::equilibriumDrag(double speed, double radius) const {
  // The drag at which the vehicle, flying wings level at its scheduled
  // attitude, produces exactly the vertical lift needed to hold a constant
  // flight path angle.
  //
  // Below this the reference is not flyable: holding it would need more lift
  // than the vehicle has, so it descends faster than planned and the drag rises
  // past the reference anyway. Above it the vehicle has lift in hand and banks
  // to throw the excess away, which is what makes bank a range control.
  //
  // It rises as the vehicle slows, because the centrifugal relief disappears.
  // That rise is the shape of an entry profile, and it comes from the vehicle
  // rather than from a curve drawn through chosen points.
  const double v = std::max(speed, kMinSpeed);
  const double g = nav::gravity(planet_, radius);
  const double centrifugal = radius > 0.0 ? v * v / radius : 0.0;
  const double net = std::max(g - centrifugal, 0.0);

  const double ld = liftToDragAt(v);
  if (ld <= 1e-6) return 0.0;
  return net / ld;
}

double DragProfile::unscaledDrag(double speed, double radius) const {
  // The reference lives between two limits the vehicle itself sets: it cannot
  // usefully fly below the equilibrium drag, and it may not exceed the load
  // factor and dynamic pressure ceilings. One parameter says where between them
  // to sit.
  //
  // This replaces a pair of hand-fitted quadratics and four velocity
  // breakpoints. Those numbers were chosen by picking a peak deceleration and
  // drawing a curve through it, which made every range prediction downstream a
  // consequence of that choice rather than of the vehicle. Deriving the shape
  // instead means a new vehicle needs no curve fitting at all.
  const double v = std::max(speed, kMinSpeed);
  const double floor = equilibriumDrag(v, radius);
  const double ceiling = dragCeiling(v);

  // With no flight condition set there is no ceiling to interpolate towards,
  // and interpolating towards an unbounded one returns an absurd reference
  // rather than an obviously wrong one. Fall back to the equilibrium drag: it
  // is the one part of the reference that needs no mass to compute, and it is
  // the conservative answer.
  if (ceiling >= 1e29) return floor;

  // Late in the entry the equilibrium drag climbs past what the load limit
  // allows. That is not a contradiction: it is the point where the vehicle can
  // no longer hold a quasi-equilibrium glide within its limits and simply
  // descends. The ceiling governs from there.
  if (floor >= ceiling) return ceiling;

  const double f = std::clamp(params_.profileAggressiveness, 0.0, 1.0);
  return floor + f * (ceiling - floor);
}

double DragProfile::drag(double speed, double radius) const {
  // The ceiling is applied here rather than in the controller so that range
  // prediction and the footprint see the same reference the vehicle will
  // actually be asked to fly. A footprint computed from an unreachable
  // reference promises range the vehicle cannot deliver.
  return std::min(scale_ * unscaledDrag(speed, radius), dragCeiling(speed));
}

double DragProfile::dragSlope(double speed, double radius) const {
  // Central difference: the reference is piecewise smooth and the segment
  // joins are exactly where an analytic derivative would be ambiguous anyway.
  const double a = drag(speed - kSpeedEpsilon, radius);
  const double b = drag(speed + kSpeedEpsilon, radius);
  return (b - a) / (2.0 * kSpeedEpsilon);
}

double DragProfile::altitudeRate(double speed, double radius) const {
  if (planet_.scaleHeight <= 0.0) return 0.0;
  const double v = std::max(speed, kMinSpeed);
  const double d = drag(v, radius);
  if (d <= 0.0) return 0.0;
  // Differentiating D = rho(h) V^2 S Cd / 2m along the trajectory with
  // Vdot = -D gives dD/dV = hdot/H + 2D/V, hence:
  return planet_.scaleHeight * (dragSlope(v, radius) - 2.0 * d / v);
}

double DragProfile::altitudeAccel(double speed, double radius) const {
  const double v = std::max(speed, kMinSpeed);
  const double a = altitudeRate(v - kSpeedEpsilon, radius);
  const double b = altitudeRate(v + kSpeedEpsilon, radius);
  const double dhdotdv = (b - a) / (2.0 * kSpeedEpsilon);
  // Chain rule with Vdot = -D along the reference.
  return -dhdotdv * drag(v, radius);
}

double DragProfile::referenceAltitude(double speed, double radius) const {
  if (planet_.scaleHeight <= 0.0 || planet_.surfaceDensity <= 0.0) return 0.0;
  if (mass_ <= 0.0 || vehicle_.referenceArea <= 0.0) return 0.0;

  const double v = std::max(speed, kMinSpeed);
  const double d = drag(v, radius);
  if (d <= 0.0) return 0.0;

  const double cd = vehicle_.aero.drag(machAt(v), aoaAt(v));
  if (cd <= 0.0) return 0.0;

  // Density that produces the reference drag at this speed, then the height
  // that density belongs to.
  const double density = 2.0 * mass_ * d / (v * v * vehicle_.referenceArea * cd);
  if (density <= 0.0) return 0.0;
  return -planet_.scaleHeight * std::log(density / planet_.surfaceDensity);
}
double DragProfile::aoaForRange(double demand, double fromSpeed, double radius,
                                double scheduledAoa, double mass, double mach,
                                double groundSpeed) {
  if (demand <= 0.0 || fromSpeed <= params_.taemVelocity) return scheduledAoa;

  const double probe = [&](double aoa) {
    setFlightCondition(mass, aoa, mach, groundSpeed);
    return rangeIntegral(params_.maxProfileScale, fromSpeed, params_.taemVelocity, radius);
  }(scheduledAoa);

  // Already able to fly a shorter track than is left: nothing to raise.
  if (probe <= demand) {
    setFlightCondition(mass, scheduledAoa, mach, groundSpeed);
    return scheduledAoa;
  }

  double lo = scheduledAoa;
  double hi = std::max(vehicle_.entryAoa, scheduledAoa);
  if (hi <= lo) {
    setFlightCondition(mass, scheduledAoa, mach, groundSpeed);
    return scheduledAoa;
  }

  for (int i = 0; i < 16; ++i) {
    const double mid = 0.5 * (lo + hi);
    setFlightCondition(mass, mid, mach, groundSpeed);
    const double range =
        rangeIntegral(params_.maxProfileScale, fromSpeed, params_.taemVelocity, radius);
    if (range > demand) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  setFlightCondition(mass, hi, mach, groundSpeed);
  return hi;
}

double DragProfile::aoaForBankAuthority(double verticalDemand, double speed, double radius,
                                        double scheduledAoa, double mass, double mach) {
  // The hard floor first. Above it the attitude is not the guidance's to spend
  // whatever the bank is doing, because it is thermal protection and this
  // project has no model of heat to argue with.
  if (!(vehicle_.entryAoaHoldMach > 0.0) || mach >= vehicle_.entryAoaHoldMach) {
    setFlightCondition(mass, scheduledAoa, mach, speed);
    return scheduledAoa;
  }
  if (!(vehicle_.entryBankAuthority > 0.0) || !(verticalDemand > 0.0)) {
    setFlightCondition(mass, scheduledAoa, mach, speed);
    return scheduledAoa;
  }

  const double wanted = std::cos(vehicle_.entryBankAuthority);

  // Does this attitude leave the wanted bank in hand?
  const auto authority = [&](double aoa) {
    setFlightCondition(mass, aoa, mach, speed);
    const double d = drag(speed, radius);
    if (!(d > 0.0)) return 1e9;
    const double available = vehicle_.aero.liftToDrag(mach, aoa);
    if (!(available > 0.0)) return 1e9;
    return (verticalDemand / d) / available;
  };

  if (authority(scheduledAoa) <= wanted) {
    setFlightCondition(mass, scheduledAoa, mach, speed);
    return scheduledAoa;
  }

  // Downwards in one degree steps, keeping the FIRST attitude that works: the
  // highest one, so the least thermal protection is given up.
  const double floorAoa = std::min(vehicle_.taemAoa, scheduledAoa);
  const double step = 1.0 * 3.14159265358979323846 / 180.0;
  for (double aoa = scheduledAoa - step; aoa > floorAoa; aoa -= step) {
    if (authority(aoa) <= wanted) {
      setFlightCondition(mass, aoa, mach, speed);
      return aoa;
    }
  }

  // Nothing in range buys it. Then the lowest attitude allowed is still the
  // best of them, because it has the most lift-to-drag - and saying so is
  // better than leaving the attitude high and the bank pinned.
  setFlightCondition(mass, floorAoa, mach, speed);
  return floorAoa;
}

double DragProfile::rangeIntegral(double scale, double fromSpeed, double toSpeed,
                                  double radius) const {
  if (scale <= 0.0 || fromSpeed <= toSpeed) return 0.0;
  const double step = (fromSpeed - toSpeed) / kRangeSteps;
  double range = 0.0;
  // Trapezoid over dR/dV = -V/D. The integrand is smooth and strictly
  // positive, so there is nothing to be gained from anything fancier.
  double previous = 0.0;
  for (int i = 0; i <= kRangeSteps; ++i) {
    const double v = toSpeed + i * step;
    // The ceiling clips the reference before the vehicle is ever asked to fly
    // it, so the integral has to see the clip. Scaling one integral by 1/scale,
    // which is what this used to do, reports a footprint edge that is out of
    // reach wherever the clip bites.
    const double d = std::min(scale * unscaledDrag(v, radius), dragCeiling(v));
    const double integrand = d > 0.0 ? v / d : 0.0;
    if (i > 0) range += 0.5 * (previous + integrand) * step;
    previous = integrand;
  }
  return range;
}

double DragProfile::predictedRange(double fromSpeed, double toSpeed, double radius) const {
  return rangeIntegral(scale_, fromSpeed, toSpeed, radius);
}

Footprint DragProfile::footprint(double speed, double radius) const {
  Footprint fp;
  const double vEnd = params_.taemVelocity;
  if (speed <= vEnd) return fp;

  fp.minRange = rangeIntegral(params_.maxProfileScale, speed, vEnd, radius);
  fp.maxRange = rangeIntegral(params_.minProfileScale, speed, vEnd, radius);
  fp.nominalRange = rangeIntegral(1.0, speed, vEnd, radius);

  // Crossrange at the bank limit.
  //
  // Lift is (L/D) times drag, so the heading turns at (L/D) D sin(bank) / V per
  // second. Time advances as dt = dV / D along the reference, and the drag
  // cancels: dpsi = (L/D) sin(bank) dV / V.
  //
  // A vehicle that banks one way the whole time ends up pointing away from the
  // target. The reachable crossrange is flown by banking one way over the first
  // half of the velocity range and the other way over the second, which is what
  // the lateral loop does with its reversals, so the heading comes back to zero
  // at the terminal interface and the lateral offset stays.
  const double bank = vehicle_.maxBankAngle;
  if (bank <= 0.0) return fp;
  const double sinBank = std::sin(bank);

  const double step = (speed - vEnd) / kRangeSteps;
  const double halfway = 0.5 * (speed + vEnd);
  double heading = 0.0;
  double cross = 0.0;
  for (int i = kRangeSteps; i > 0; --i) {
    const double v = vEnd + i * step;
    const double d = drag(v, radius);
    if (d <= 0.0 || v <= 0.0) continue;
    const double ld = liftToDragAt(v);
    const double sign = v > halfway ? 1.0 : -1.0;
    heading += sign * ld * sinBank * step / v;
    cross += std::sin(heading) * (v / d) * step;
  }
  fp.maxCrossrange = std::fabs(cross);
  fp.usableCrossrange = fp.maxCrossrange * params_.crossrangeMargin;
  return fp;
}

RangeSolution DragProfile::solveForRange(double rangeToGo, double speed, double radius) const {
  RangeSolution out;
  out.scale = scale_;
  out.requiredScale = scale_;
  out.demand = rangeToGo;
  if (speed <= params_.taemVelocity) return out;

  // The two edges of what this profile can fly from here. These are the honest
  // saturation test. The flag they replace compared the demand against a scale
  // derived from the scale currently flown, which lags the truth by the whole
  // travel of the scale rate limiter.
  out.minRange = rangeIntegral(params_.maxProfileScale, speed, params_.taemVelocity, radius);
  out.maxRange = rangeIntegral(params_.minProfileScale, speed, params_.taemVelocity, radius);
  if (out.maxRange <= 0.0) return out;

  if (rangeToGo < out.minRange) {
    out.margin = rangeToGo - out.minRange;
  } else if (rangeToGo > out.maxRange) {
    out.margin = rangeToGo - out.maxRange;
  }

  // A demand of zero or less is not a missing input. It is the extreme long
  // case: the vehicle is already at or inside the range the terminal phase
  // needs, with entry speed still on it. Returning here reporting nothing is
  // what let the range loop go quiet for the last stretch of a flight that
  // ended tens of kilometres out, so it reports the margin and asks for
  // everything the profile has before it returns.
  if (rangeToGo <= 0.0) {
    out.requiredScale = params_.maxProfileScale;
    out.scale = params_.maxProfileScale;
    return out;
  }

  const double predicted = rangeIntegral(scale_, speed, params_.taemVelocity, radius);
  if (predicted <= 0.0) return out;

  // Predicted range is inversely proportional to the scale while the ceiling is
  // clear of the reference, so the scale that nulls the range error needs no
  // search. Where the ceiling does clip, this is an estimate and minRange above
  // is not, which is why the decision is taken on margin and never on this.
  out.requiredScale = scale_ * predicted / rangeToGo;
  out.scale = std::clamp(out.requiredScale, params_.minProfileScale, params_.maxProfileScale);
  return out;
}

}  // namespace guidance
}  // namespace deorb

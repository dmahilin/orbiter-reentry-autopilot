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

}  // namespace

void DragProfile::configure(const GuidanceParams &params, const PlanetModel &planet,
                            const VehicleProfile &vehicle) {
  params_ = params;
  planet_ = planet;
  vehicle_ = vehicle;
  scale_ = 1.0;
}

double DragProfile::liftToDragAt(double speed) const {
  // Follows the attitude actually being flown when one has been set, because
  // the angle of attack bleeds off during the entry and lift-to-drag moves a
  // long way with it. Falls back to the entry attitude for queries made before
  // the vehicle is in the loop, such as footprint reports.
  const double sound = planet_.speedOfSoundSL > 0.0 ? planet_.speedOfSoundSL : 1.0;
  const double aoa = mass_ > 0.0 ? aoa_ : vehicle_.entryAoa;
  const double mach = mach_ > 0.0 ? mach_ : speed / sound;
  return vehicle_.aero.liftToDrag(mach, aoa);
}

void DragProfile::setFlightCondition(double mass, double aoa, double mach) {
  mass_ = mass;
  aoa_ = aoa;
  mach_ = mach;
}

double DragProfile::dragCeiling(double speed) const {
  if (mass_ <= 0.0) return 1e30;

  // Falls back to deriving Mach from the profile speed only when no flight
  // condition has been given, which is the still-air case anyway.
  const double sound = planet_.speedOfSoundSL > 0.0 ? planet_.speedOfSoundSL : 1.0;
  const double mach = mach_ > 0.0 ? mach_ : std::max(speed, kMinSpeed) / sound;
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
    const double ld = vehicle_.aero.liftToDrag(mach, aoa_);
    const double perDrag = std::sqrt(1.0 + ld * ld);
    if (perDrag > 0.0) ceiling = vehicle_.maxLoadFactor * g0 / perDrag;
  }

  // Dynamic pressure, from D = q S Cd / m.
  if (vehicle_.maxDynPressure > 0.0 && vehicle_.referenceArea > 0.0) {
    const double cd = vehicle_.aero.drag(mach, aoa_);
    const double atLimit = vehicle_.maxDynPressure * vehicle_.referenceArea * cd / mass_;
    ceiling = std::min(ceiling, atLimit);
  }

  return ceiling;
}

void DragProfile::setScale(double scale) {
  if (!std::isfinite(scale)) return;
  scale_ = std::clamp(scale, params_.minProfileScale, params_.maxProfileScale);
}

Phase DragProfile::phaseForVelocity(double speed) const {
  if (speed <= params_.taemVelocity) return Phase::Taem;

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

double DragProfile::predictedRange(double fromSpeed, double toSpeed, double radius) const {
  if (fromSpeed <= toSpeed) return 0.0;
  const double step = (fromSpeed - toSpeed) / kRangeSteps;
  double range = 0.0;
  // Trapezoid over dR/dV = -V/D. The integrand is smooth and strictly
  // positive, so there is nothing to be gained from anything fancier.
  double previous = 0.0;
  for (int i = 0; i <= kRangeSteps; ++i) {
    const double v = toSpeed + i * step;
    const double d = drag(v, radius);
    const double integrand = d > 0.0 ? v / d : 0.0;
    if (i > 0) range += 0.5 * (previous + integrand) * step;
    previous = integrand;
  }
  return range;
}

double DragProfile::rangeAtScale(double scale, double fromSpeed, double toSpeed,
                                 double radius) const {
  if (scale <= 0.0 || fromSpeed <= toSpeed) return 0.0;
  // predictedRange is inversely proportional to the scale, so there is no need
  // to re-integrate at a different one.
  return predictedRange(fromSpeed, toSpeed, radius) * scale_ / scale;
}

Footprint DragProfile::footprint(double speed, double radius) const {
  Footprint fp;
  const double vEnd = params_.taemVelocity;
  if (speed <= vEnd) return fp;

  fp.minRange = rangeAtScale(params_.maxProfileScale, speed, vEnd, radius);
  fp.maxRange = rangeAtScale(params_.minProfileScale, speed, vEnd, radius);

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

double DragProfile::scaleForRange(double rangeToGo, double speed, double radius,
                                  bool &clamped) const {
  clamped = false;
  if (rangeToGo <= 0.0 || speed <= params_.taemVelocity) return scale_;

  // Predicted range is inversely proportional to the scale, so the scale that
  // nulls the range error is available in closed form.
  const double predicted = predictedRange(speed, params_.taemVelocity, radius);
  if (predicted <= 0.0) return scale_;

  const double wanted = scale_ * predicted / rangeToGo;
  const double limited = std::clamp(wanted, params_.minProfileScale, params_.maxProfileScale);
  clamped = std::fabs(limited - wanted) > 1e-9;
  return limited;
}

}  // namespace guidance
}  // namespace deorb

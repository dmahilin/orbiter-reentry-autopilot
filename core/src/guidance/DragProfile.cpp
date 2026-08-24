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

double quadratic(double c0, double c1, double c2, double v) {
  return c0 + c1 * v + c2 * v * v;
}

}  // namespace

void DragProfile::configure(const GuidanceParams &params, const PlanetModel &planet,
                            const VehicleProfile &vehicle) {
  params_ = params;
  planet_ = planet;
  vehicle_ = vehicle;
  scale_ = 1.0;
}

double DragProfile::liftToDragAt(double speed) const {
  // Entry is flown at the profile's entry attitude, and Mach follows from the
  // speed of sound the adapter read off the planet. Nothing here is specific to
  // any particular planet or vehicle.
  const double sound = planet_.speedOfSoundSL > 0.0 ? planet_.speedOfSoundSL : 1.0;
  return vehicle_.aero.liftToDrag(speed / sound, vehicle_.entryAoa);
}

void DragProfile::setScale(double scale) {
  if (!std::isfinite(scale)) return;
  scale_ = std::clamp(scale, params_.minProfileScale, params_.maxProfileScale);
}

Phase DragProfile::phaseForVelocity(double speed) const {
  if (speed > params_.tempEndVelocity) return Phase::TemperatureControl;
  if (speed > params_.transitionVelocity) {
    // Equilibrium glide runs until its reference drag rises to the constant
    // drag level, after which holding constant drag is the tighter constraint.
    return Phase::EquilibriumGlide;
  }
  if (speed > params_.taemVelocity) return Phase::Transition;
  return Phase::Taem;
}

double DragProfile::unscaledDrag(double speed, double radius) const {
  const double v = std::max(speed, kMinSpeed);

  if (v > params_.tempEndVelocity) {
    // Two quadratic segments in velocity, meeting at the breakpoint.
    if (v >= params_.tempBreakVelocity) {
      return quadratic(params_.tempC0, params_.tempC1, params_.tempC2, v);
    }
    return quadratic(params_.tempD0, params_.tempD1, params_.tempD2, v);
  }

  if (v > params_.transitionVelocity) {
    // Equilibrium glide: constant flight path angle means the vertical lift
    // exactly balances gravity less the centrifugal term, so the drag follows
    // from the lift-to-drag ratio the vehicle is flying at.
    const double g = nav::gravity(planet_, radius);
    const double centrifugal = radius > 0.0 ? v * v / radius : 0.0;
    const double net = g - centrifugal;
    const double ldCos = params_.equilibriumLdCos;
    const double equilibrium = ldCos > 0.0 ? std::max(net, 0.0) / ldCos : 0.0;
    // Constant drag takes over as soon as it is the higher demand.
    return std::max(equilibrium, params_.constantDragLevel);
  }

  // Transition: linear in energy between the constant drag level and the TAEM
  // interface. Energy is quadratic in velocity, so in velocity this segment is
  // a parabola, which is what makes it blend smoothly into the constant drag
  // segment above it.
  const double vHigh = params_.transitionVelocity;
  const double vLow = params_.taemVelocity;
  if (!(vHigh > vLow)) return params_.constantDragLevel;
  const double eHigh = vHigh * vHigh;
  const double eLow = vLow * vLow;
  const double e = v * v;
  const double f = (e - eLow) / (eHigh - eLow);
  return params_.taemDrag + f * (params_.constantDragLevel - params_.taemDrag);
}

double DragProfile::drag(double speed, double radius) const {
  return scale_ * unscaledDrag(speed, radius);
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

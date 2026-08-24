#include "deorb/core/terminal/TaemTerminal.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace deorb {
namespace terminal {

namespace {

constexpr double kPi = 3.14159265358979323846;

// Bank held around the heading alignment circle. A choice, but a mild one: it
// sets how tight the turn is and therefore how much room the approach needs.
// Steeper costs energy and passenger comfort, shallower needs a bigger circle.
constexpr double kHacBank = 35.0 * kPi / 180.0;

// Normal load factor used to size the flare. The pull-up radius that changes
// flight path angle from the outer slope to the inner one follows from it.
constexpr double kFlareLoadFactor = 1.5;

// How far down the centreline the vehicle rolls out of the alignment turn,
// expressed in alignment radii. Far enough to settle on the centreline and
// capture the glide slope before the flare.
constexpr double kFinalDistanceInRadii = 2.0;

// Lateral capture gains. These are gains and they are placeholders until
// flown: heading demand per unit of cross-track error, and bank per unit of
// heading error.
constexpr double kCrossTrackGain = 3.0e-4;  // [rad per m]
constexpr double kHeadingGain = 2.0;        // [rad of bank per rad of heading]
constexpr double kHacCaptureGain = 2.0;     // [rad per unit radius error]

// Altitude above the reference profile feeds the speedbrake: being high is an
// energy excess and the speedbrake is what spends it. Placeholder gain.
constexpr double kAltitudeToSpeedbrake = 2.0e-3;  // [fraction per m]

constexpr double kMinSpeed = 1.0;

}  // namespace

const char *TaemTerminal::legName(Leg leg) {
  switch (leg) {
    case Leg::Acquire: return "ACQUIRE";
    case Leg::Hac: return "HAC";
    case Leg::Final: return "FINAL";
    case Leg::Flare: return "FLARE";
    case Leg::Rollout: return "ROLLOUT";
    case Leg::Stopped: return "STOPPED";
  }
  return "UNKNOWN";
}

bool TaemTerminal::configure(const VehicleProfile &profile, const PlanetModel &planet,
                             std::string &error) {
  std::vector<std::string> missing;
  if (!profile.validate(missing)) {
    error = "profile incomplete: " + missing.front();
    return false;
  }
  if (profile.aero.empty()) {
    error = "profile has no aerodynamic table";
    return false;
  }

  vehicle_ = profile;
  planet_ = planet;

  const double sound = planet.speedOfSoundSL > 0.0 ? planet.speedOfSoundSL : 340.0;
  const double g0 = planet.meanRadius > 0.0
                        ? planet.mu / (planet.meanRadius * planet.meanRadius)
                        : 9.81;

  geometry_ = DerivedGeometry{};
  geometry_.approachSpeed = profile.approachSpeed;
  geometry_.touchdownSpeed = profile.touchdownSpeed;

  // Glide slopes, from the vehicle's own drag polar at the approach attitude.
  //
  // An unpowered vehicle in equilibrium descends at the angle whose tangent is
  // the inverse of its lift-to-drag ratio. Clean, that is the shallowest it can
  // fly, which is the inner slope. With the speedbrake out it is steeper, and
  // that is the outer slope: the extra drag is exactly the energy control the
  // approach needs.
  const double approachMach = profile.approachSpeed / sound;

  // Approach attitude is the one that glides best, found by searching the
  // table. Using the terminal angle of attack instead put DeltaGlider at
  // lift-to-drag 4.8 and a 12 degree final approach, when the same vehicle
  // reaches 7 a few degrees lower.
  geometry_.bestLiftToDrag = 0.0;
  geometry_.bestGlideAoa = profile.taemAoa;
  for (double candidate : profile.aero.aoaAxis()) {
    if (candidate <= 0.0) continue;
    const double ld = profile.aero.liftToDrag(approachMach, candidate);
    if (ld > geometry_.bestLiftToDrag) {
      geometry_.bestLiftToDrag = ld;
      geometry_.bestGlideAoa = candidate;
    }
  }
  const double aoa = geometry_.bestGlideAoa;
  const double cl = profile.aero.lift(approachMach, aoa);
  const double cdClean = profile.aero.drag(approachMach, aoa);
  if (cl <= 0.0 || cdClean <= 0.0) {
    error = "vehicle produces no lift at the terminal attitude";
    return false;
  }

  const double brakeCd = profile.referenceArea > 0.0
                             ? profile.speedbrakeDragArea / profile.referenceArea
                             : 0.0;
  geometry_.innerGlideSlope = std::atan(cdClean / cl);
  geometry_.outerGlideSlope = std::atan((cdClean + brakeCd) / cl);

  if (!(geometry_.outerGlideSlope > geometry_.innerGlideSlope)) {
    error = "speedbrake produces no usable glide slope range";
    return false;
  }

  // Heading alignment radius: the turn the vehicle can hold at the speed the
  // turn is actually flown at, which is the approach speed and not the
  // terminal interface speed. Using the interface speed gave a 71 km circle
  // for a vehicle that lands in 2 km.
  const double turnSpeed = profile.approachSpeed;
  geometry_.hacRadius = turnSpeed * turnSpeed / (g0 * std::tan(kHacBank));
  geometry_.finalDistance = kFinalDistanceInRadii * geometry_.hacRadius;

  // Flare altitude: the height lost pulling up from the outer slope to the
  // inner one at the flare load factor. The pull-up radius is V^2 divided by
  // the normal acceleration available above one g.
  const double pullUpRadius =
      profile.approachSpeed * profile.approachSpeed / (g0 * (kFlareLoadFactor - 1.0));
  geometry_.flareAltitude =
      pullUpRadius * (std::cos(geometry_.innerGlideSlope) - std::cos(geometry_.outerGlideSlope));

  // Ground range this phase consumes, which is what the entry range control
  // must leave unflown. The alignment turn is roughly three quarters of a
  // circle plus the run down final from the glide slope intercept.
  // The descent from the terminal interface down to the alignment turn is
  // flown on the outer slope, so the range it eats follows from the height
  // to lose there.
  const double interfaceHeight = 30000.0;
  const double glideRange = interfaceHeight / std::tan(geometry_.outerGlideSlope);
  geometry_.consumedRange = 1.5 * kPi * geometry_.hacRadius + geometry_.finalDistance + glideRange;

  error.clear();
  return true;
}

void TaemTerminal::reset(const VehicleState &state, const nav::NavSolution &navSolution,
                         const Target &target) {
  phase_ = Phase::Taem;
  leg_ = Leg::Acquire;
  stopped_ = false;
  touchdownTime_ = -1.0;

  // Put the alignment circle on the side the vehicle is already on, so the turn
  // is towards the centreline rather than across it.
  const RunwayFrame frame = runwayFrame(state, target);
  hacSide_ = frame.y >= 0.0 ? 1 : -1;

  diagnostics_ = Diagnostics{};
  diagnostics_.regulatedQuantity = "ALTITUDE";
  (void)navSolution;
}

TaemTerminal::RunwayFrame TaemTerminal::runwayFrame(const VehicleState &state,
                                                    const Target &target) const {
  RunwayFrame frame;
  const double radius = planet_.meanRadius + target.elevation;
  const double range = nav::greatCircleRange(state.lat, state.lon, target.lat, target.lon, radius);
  const double bearing = nav::greatCircleBearing(state.lat, state.lon, target.lat, target.lon);

  // The vector from the threshold to the vehicle points the opposite way.
  const double fromThreshold = nav::wrapPi(bearing + kPi - target.heading);
  frame.x = range * std::cos(fromThreshold);
  frame.y = range * std::sin(fromThreshold);
  frame.distanceToThreshold = range;
  frame.headingError = nav::wrapPi(state.heading - target.heading);
  return frame;
}

double TaemTerminal::glideSlopeAltitude(double distanceToThreshold) const {
  const double flareDistance = geometry_.flareAltitude / std::tan(geometry_.innerGlideSlope);
  if (distanceToThreshold <= flareDistance) {
    return distanceToThreshold * std::tan(geometry_.innerGlideSlope);
  }
  return geometry_.flareAltitude +
         (distanceToThreshold - flareDistance) * std::tan(geometry_.outerGlideSlope);
}

double TaemTerminal::aoaForSpeed(const VehicleState &state, double referenceSpeed) const {
  // The lift coefficient that would hold the flight path at the reference
  // speed, applied at the density the vehicle is actually in.
  //
  // This is speed stable without a gain. Flying faster than the reference
  // means the same coefficient produces more lift than the weight component,
  // the path bends up, and the vehicle slows. Flying slower does the reverse.
  // Commanding attitude for flight path instead is unstable on the back side
  // of the drag curve: it answers a slow, sinking vehicle by asking for more
  // lift, which is more drag, which is slower still.
  const double area = vehicle_.referenceArea;
  if (area <= 0.0 || state.mass <= 0.0) return vehicle_.taemAoa;

  const double speed = std::max(state.speed, kMinSpeed);
  const double reference = std::max(referenceSpeed, kMinSpeed);
  const double g = nav::gravity(planet_, state.radius);
  const double normalWeight = g * std::cos(state.fpa) - speed * speed / state.radius;

  // Bank tilts the lift vector, so more is needed to hold the same path.
  const double bankRelief = std::max(std::cos(state.bank), 0.3);
  double requiredLift = state.mass * std::max(normalWeight, 0.0) / bankRelief;

  // Never ask for more than the design load factor, whatever the geometry
  // says. Without this the flare demands whatever lift the arithmetic
  // produces and the vehicle pulls 9 g on short final.
  const double g0 = planet_.meanRadius > 0.0
                        ? planet_.mu / (planet_.meanRadius * planet_.meanRadius)
                        : 9.81;
  if (vehicle_.maxLoadFactor > 0.0) {
    requiredLift = std::min(requiredLift, vehicle_.maxLoadFactor * state.mass * g0);
  }

  // Evaluate the coefficient at the reference dynamic pressure rather than
  // the actual one: that is what turns it into a speed hold.
  const double density = std::max(state.density, 1e-6);
  const double referencePressure = 0.5 * density * reference * reference;
  const double cl = requiredLift / (std::max(referencePressure, 1.0) * area);

  const double sound = planet_.speedOfSoundSL > 0.0 ? planet_.speedOfSoundSL : 340.0;
  return vehicle_.aero.aoaForLift(speed / sound, cl);
}

double TaemTerminal::bankForHeading(const VehicleState &state, double desiredHeading) const {
  const double error = nav::wrapPi(desiredHeading - state.heading);
  const double bank = kHeadingGain * error;
  return std::clamp(bank, -vehicle_.maxBankAngle, vehicle_.maxBankAngle);
}

Command TaemTerminal::update(const VehicleState &state, const nav::NavSolution &navSolution,
                             const Target &target, double dt) {
  (void)navSolution;
  (void)dt;

  Command command;
  command.valid = true;

  const RunwayFrame frame = runwayFrame(state, target);
  const double heightAboveRunway = state.altitude - target.elevation;
  const double speed = std::max(state.speed, kMinSpeed);

  // Alignment circle, tangent to the extended centreline at the rollout point.
  const double centreX = -geometry_.finalDistance;
  const double centreY = hacSide_ * geometry_.hacRadius;
  const double toCentreX = centreX - frame.x;
  const double toCentreY = centreY - frame.y;
  const double distanceToCentre = std::sqrt(toCentreX * toCentreX + toCentreY * toCentreY);

  double desiredHeading = target.heading;

  switch (leg_) {
    case Leg::Acquire:
    case Leg::Hac: {
      // Fly the circle. Perpendicular to the radius when on it, turned towards
      // or away from the centre when off it, which captures from either side.
      const double bearingToCentre = target.heading + std::atan2(toCentreY, toCentreX);
      const double radiusError = geometry_.hacRadius > 0.0
                                     ? (distanceToCentre - geometry_.hacRadius) /
                                           geometry_.hacRadius
                                     : 0.0;
      const double capture =
          std::clamp(kHacCaptureGain * radiusError, -0.5 * kPi, 0.5 * kPi);
      desiredHeading = bearingToCentre + hacSide_ * (0.5 * kPi - capture);

      if (std::fabs(distanceToCentre - geometry_.hacRadius) < 0.25 * geometry_.hacRadius) {
        leg_ = Leg::Hac;
      }
      // Roll out when pointing down the runway and near the centreline.
      if (leg_ == Leg::Hac && std::fabs(frame.headingError) < 0.15 &&
          std::fabs(frame.y) < 0.3 * geometry_.hacRadius && frame.x < 0.0) {
        leg_ = Leg::Final;
        phase_ = Phase::Approach;
      }
      break;
    }
    case Leg::Final:
    case Leg::Flare: {
      // Centreline capture: steer proportionally to the lateral offset.
      const double correction =
          std::clamp(-kCrossTrackGain * frame.y, -0.5 * kPi, 0.5 * kPi);
      desiredHeading = target.heading + correction;
      if (heightAboveRunway <= geometry_.flareAltitude) {
        leg_ = Leg::Flare;
        phase_ = Phase::Approach;
      }
      break;
    }
    case Leg::Rollout:
    case Leg::Stopped:
      desiredHeading = target.heading;
      break;
  }

  // Touchdown and rollout.
  if (state.onGround || heightAboveRunway <= 0.5) {
    if (leg_ != Leg::Rollout && leg_ != Leg::Stopped) {
      leg_ = Leg::Rollout;
      phase_ = Phase::Rollout;
      touchdownTime_ = state.time;
    }
    if (speed < 1.0) {
      leg_ = Leg::Stopped;
      stopped_ = true;
      phase_ = Phase::Complete;
    }
  }

  command.bank = leg_ == Leg::Rollout || leg_ == Leg::Stopped
                     ? 0.0
                     : bankForHeading(state, desiredHeading);

  // Vertical guidance. The speedbrake flies the path and the attitude flies the
  // speed, which is the way a steep-approach glider is flown.
  double referenceAltitude = glideSlopeAltitude(
      leg_ == Leg::Final || leg_ == Leg::Flare ? std::max(-frame.x, 0.0)
                                               : frame.distanceToThreshold);

  const double altitudeError = heightAboveRunway - referenceAltitude;

  if (leg_ == Leg::Rollout || leg_ == Leg::Stopped) {
    command.aoa = 0.0;
    command.speedbrake = 1.0;
    command.gearDown = true;
  } else {
    // Reference speed: approach speed until the flare, then bleed to the
    // touchdown speed as the runway comes up.
    double referenceSpeed = geometry_.approachSpeed;
    if (leg_ == Leg::Flare && geometry_.flareAltitude > 0.0) {
      const double f = std::clamp(heightAboveRunway / geometry_.flareAltitude, 0.0, 1.0);
      referenceSpeed = geometry_.touchdownSpeed +
                       f * (geometry_.approachSpeed - geometry_.touchdownSpeed);
    }

    command.aoa = aoaForSpeed(state, referenceSpeed);

    // High on the profile means too much energy, which the speedbrake spends.
    command.speedbrake = std::clamp(kAltitudeToSpeedbrake * altitudeError, 0.0, 1.0);
    command.gearDown = heightAboveRunway <= vehicle_.gearDownAltitude;
  }

  diagnostics_.reference = referenceAltitude;
  diagnostics_.actual = heightAboveRunway;
  diagnostics_.error = heightAboveRunway - referenceAltitude;
  diagnostics_.altitudeError = diagnostics_.error;
  diagnostics_.lateralError = frame.y;
  diagnostics_.onHac = leg_ == Leg::Hac || leg_ == Leg::Acquire;
  diagnostics_.regulatedQuantity = legName(leg_);
  return command;
}

bool TaemTerminal::finished(const VehicleState &state) const {
  (void)state;
  return stopped_;
}

}  // namespace terminal
}  // namespace deorb

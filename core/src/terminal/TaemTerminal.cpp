#include "deorb/core/terminal/TaemTerminal.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace deorb {
namespace terminal {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kMinSpeed = 1.0;

// --- What transfers from TM-104744 and what does not -------------------------
//
// The Shuttle document supplies two kinds of number. Dimensionless shape
// constants describe the response you want and carry over to any vehicle.
// Dimensional constants describe the Shuttle and carry over to nothing.
//
// Everything below is of the first kind. Everything of the second kind is
// derived in configure() from this vehicle's own limits.

// Damping of the vertical controller. Section 3.10 works out 0.9, just under
// critical, and explains that the gain ratio is held constant so the damping
// stays put as the frequency is scheduled.
constexpr double kVerticalDamping = 0.9;

// Damping of the alignment turn controller. Section 3.12 gives 1.5,
// deliberately overdamped: overshooting the spiral throws the vehicle off the
// centreline at the point where there is least room to recover.
constexpr double kTurnDamping = 1.5;

// Bank commanded per unit heading error while acquiring the alignment path,
// section 3.12. Dimensionless, so the resulting time constant follows from the
// vehicle's own speed: tau = V / (k g cos gamma).
constexpr double kAcquireHeadingGain = 2.5;

// Bank per unit lateral offset and per unit lateral rate on pre-final,
// expressed against the alignment radius so they scale with the vehicle rather
// than with the Shuttle. Section 3.12 gives the structure, not these values.
constexpr double kPrefinalOffsetGain = 1.2;
constexpr double kPrefinalRateGain = 2.5;

// Largest altitude error the vertical loop is asked to remove at full
// authority. Sizing the loop against this and the load factor limit is what
// turns the natural frequency into a derived quantity.
constexpr double kSizingAltitudeError = 2000.0;  // [m]

// Speedbrake controller, proportional plus integral on dynamic pressure error,
// section 3.11. Normalised by the reference pressure so the gains are
// dimensionless.
constexpr double kSpeedbrakeProportional = 1.5;
constexpr double kSpeedbrakeIntegral = 0.10;

// Bank limits by phase, section 3.12. Fractions of the vehicle's own limit
// rather than the Shuttle's degrees.
constexpr double kBankLimitSTurn = 0.55;
constexpr double kBankLimitAcquire = 0.55;
constexpr double kBankLimitTurn = 0.70;
constexpr double kBankLimitPrefinal = 0.35;

// The alignment turn is entered when the vehicle is within ten per cent of the
// turn radius, section 3.9. Earlier gives a bank sign reversal, later an
// overshoot of the spiral.
constexpr double kTurnEntryMargin = 1.1;

double median(double a, double b, double c) {
  return std::max(std::min(a, b), std::min(std::max(a, b), c));
}

}  // namespace

const char *TaemTerminal::legName(Leg leg) {
  switch (leg) {
    case Leg::STurn: return "S-TURN";
    case Leg::Acquire: return "ACQUIRE";
    case Leg::HacTurn: return "HAC TURN";
    case Leg::Prefinal: return "PREFINAL";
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

  // Approach attitude: the one that glides best, searched for in the table.
  const double approachMach = profile.approachSpeed / sound;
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

  const double cl = profile.aero.lift(approachMach, geometry_.bestGlideAoa);
  const double cdClean = profile.aero.drag(approachMach, geometry_.bestGlideAoa);
  if (cl <= 0.0 || cdClean <= 0.0) {
    error = "vehicle produces no lift at the approach attitude";
    return false;
  }

  // Outer glide slope: the equilibrium descent with the speedbrake out. That
  // extra drag is the energy control the approach runs on.
  const double brakeCd = profile.referenceArea > 0.0
                             ? profile.speedbrakeDragArea / profile.referenceArea
                             : 0.0;
  geometry_.outerGlideSlope = std::atan((cdClean + brakeCd) / cl);

  // Inner glide slope is NOT the clean equilibrium glide. The Shuttle flies
  // 1.5 degrees on a vehicle whose lift-to-drag could never sustain it: the
  // shallow segment is flown decelerating, trading speed for a flatter path
  // over the last few seconds. So it is a kinematic choice bounded by the speed
  // the vehicle is willing to give up between the flare and touchdown, not
  // something the drag polar can be asked for.
  //
  // Energy: the height not lost is the kinetic energy spent.
  const double speedGiven = std::max(profile.approachSpeed - profile.touchdownSpeed, 1.0);
  const double energyHeight =
      (profile.approachSpeed * profile.approachSpeed -
       profile.touchdownSpeed * profile.touchdownSpeed) / (2.0 * g0);
  const double flarePathLength = std::max(energyHeight / std::tan(geometry_.outerGlideSlope), 1.0);
  geometry_.innerGlideSlope =
      std::atan(std::max(energyHeight * 0.15 / flarePathLength, 0.01));
  (void)speedGiven;

  // Alignment spiral. RF is the radius at rollout, from the turn the vehicle
  // holds at approach speed and its own bank limit for the turn phase.
  const double turnBank = kBankLimitTurn * profile.maxBankAngle;
  const double turnSpeed = profile.approachSpeed;
  geometry_.hacRadius = turnSpeed * turnSpeed / (g0 * std::tan(turnBank));

  // R1 opens the spiral with turn angle. Half a radius per radian keeps the
  // entry to the turn wide, which is what the spiral was introduced for: a
  // constant radius has no way to absorb an energy error.
  geometry_.hacRadiusGain = 0.5 * geometry_.hacRadius;
  geometry_.finalDistance = 2.0 * geometry_.hacRadius;

  // Flare altitude: the height lost pulling from the outer slope to the inner
  // one at the load factor the vehicle is allowed.
  const double flareLoad = std::max(vehicle_.maxLoadFactor, 1.2);
  const double pullUpRadius =
      profile.approachSpeed * profile.approachSpeed / (g0 * (flareLoad - 1.0));
  geometry_.flareAltitude =
      pullUpRadius * (std::cos(geometry_.innerGlideSlope) - std::cos(geometry_.outerGlideSlope));

  // Dynamic pressure held on the outer slope, from the approach speed and the
  // density at a representative approach altitude.
  const double approachDensity =
      planet.surfaceDensity > 0.0 && planet.scaleHeight > 0.0
          ? planet.surfaceDensity * std::exp(-2000.0 / planet.scaleHeight)
          : 1.2;
  geometry_.referenceDynPressure =
      0.5 * approachDensity * profile.approachSpeed * profile.approachSpeed;

  // Ground range this phase consumes: three quarters of the spiral, the run
  // down final, and the descent from the terminal interface on the outer slope.
  const double interfaceHeight = 30000.0;
  const double meanRadius = geometry_.hacRadius + 0.5 * kPi * geometry_.hacRadiusGain;
  geometry_.consumedRange = 1.5 * kPi * meanRadius + geometry_.finalDistance +
                            interfaceHeight / std::tan(geometry_.outerGlideSlope);

  // Vertical loop bandwidth, derived rather than copied. A second order
  // controller answers an altitude error of Dh with a vertical acceleration of
  // wn^2 Dh, so requiring that to stay inside the load factor allowance for the
  // largest error worth correcting fixes the frequency:
  //
  //   wn <= sqrt( (n_max - 1) g / Dh_max )
  //
  // For DeltaGlider at 2.5 g and 2 km of error this gives 0.086 rad/s, which
  // lands inside the Shuttle's own 0.054 to 0.179 range. Arriving there from
  // this vehicle's limits rather than copying the number is the point: a
  // vehicle with a different load factor allowance gets a different answer.
  const double allowance = std::max(vehicle_.maxLoadFactor - 1.0, 0.2) * g0;
  verticalFrequency_ = std::sqrt(allowance / kSizingAltitudeError);
  verticalDamping_ = kVerticalDamping;

  error.clear();
  return true;
}

void TaemTerminal::reset(const VehicleState &state, const nav::NavSolution &navSolution,
                         const Target &target) {
  phase_ = Phase::Taem;
  leg_ = Leg::Acquire;
  stopped_ = false;
  speedbrakeIntegral_ = 0.0;

  const RunwayFrame frame = runwayFrame(state, target);
  hacSide_ = frame.y >= 0.0 ? 1 : -1;

  terminal_ = TerminalState{};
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

  const double fromThreshold = nav::wrapPi(bearing + kPi - target.heading);
  frame.x = range * std::cos(fromThreshold);
  frame.y = range * std::sin(fromThreshold);
  frame.range = range;
  frame.headingError = nav::wrapPi(state.heading - target.heading);
  return frame;
}

double TaemTerminal::spiralRadius(double turnAngle) const {
  return geometry_.hacRadius + geometry_.hacRadiusGain * std::max(turnAngle, 0.0);
}

double TaemTerminal::predictedRange(const RunwayFrame &frame, const VehicleState &state,
                                    double &turnAngle, double &turnRadius) const {
  // Ground track predictor, section 3.7. Range the long way: to the alignment
  // spiral, around it, and down final. Using straight line distance instead
  // makes every reference profile wrong by the length of the turn, which is
  // most of the terminal phase.
  const double centreX = -geometry_.finalDistance;
  const double centreY = hacSide_ * geometry_.hacRadius;
  const double toCentreX = centreX - frame.x;
  const double toCentreY = centreY - frame.y;
  const double distanceToCentre = std::sqrt(toCentreX * toCentreX + toCentreY * toCentreY);

  // Turn angle still to fly: the angle from the vehicle's radial to the rollout
  // radial, measured the way the vehicle turns.
  const double vehicleRadial = std::atan2(frame.y - centreY, frame.x - centreX);
  const double rolloutRadial = std::atan2(0.0 - centreY, -geometry_.finalDistance - centreX);
  double sweep = hacSide_ > 0 ? vehicleRadial - rolloutRadial : rolloutRadial - vehicleRadial;
  sweep = nav::wrapTwoPi(sweep);
  turnAngle = sweep;
  turnRadius = spiralRadius(sweep);

  // Around the spiral: the integral of R dpsi over the remaining sweep.
  const double aroundSpiral =
      geometry_.hacRadius * sweep + 0.5 * geometry_.hacRadiusGain * sweep * sweep;

  // Straight to the spiral from where the vehicle is, if outside it.
  const double toSpiral = std::max(distanceToCentre - turnRadius, 0.0);

  (void)state;
  return toSpiral + aroundSpiral + geometry_.finalDistance;
}

double TaemTerminal::referenceAltitude(double predicted) const {
  // Two segments: the shallow inner slope near the runway and the steep outer
  // slope beyond the flare, exactly the two-part glide slope the approach is
  // flown on.
  const double flareRange = geometry_.flareAltitude / std::tan(geometry_.innerGlideSlope);
  if (predicted <= flareRange) return predicted * std::tan(geometry_.innerGlideSlope);
  return geometry_.flareAltitude +
         (predicted - flareRange) * std::tan(geometry_.outerGlideSlope);
}

double TaemTerminal::referenceAltitudeRate(double predicted, double speed) const {
  const double flareRange = geometry_.flareAltitude / std::tan(geometry_.innerGlideSlope);
  const double slope =
      predicted <= flareRange ? geometry_.innerGlideSlope : geometry_.outerGlideSlope;
  return -speed * std::sin(slope);
}

double TaemTerminal::referenceEnergy(double predicted) const {
  // Energy over weight along the reference: the reference altitude plus the
  // velocity head the approach speed represents. E/W = h + V^2/(2g), section
  // 2.0.
  const double g0 = planet_.meanRadius > 0.0
                        ? planet_.mu / (planet_.meanRadius * planet_.meanRadius)
                        : 9.81;
  const double head = geometry_.approachSpeed * geometry_.approachSpeed / (2.0 * g0);
  return referenceAltitude(predicted) + head;
}

double TaemTerminal::verticalCommand(double error, double rateError) const {
  // Second order: hddot_c = wn^2 e + 2 zeta wn edot. The gains are not
  // independent knobs; they follow from the frequency and damping chosen in
  // configure().
  const double wn = verticalFrequency_;
  return wn * wn * error + 2.0 * verticalDamping_ * wn * rateError;
}

double TaemTerminal::aoaForVerticalAccel(const VehicleState &state, double verticalAccel,
                                         double bank) const {
  // Section 3.10 relates commanded vertical acceleration to lift:
  //   hddot = L (cos(bank) cos(gamma) - sin(gamma)/(L/D)) / M - g
  // Solve for the lift, then for the coefficient, then for the attitude. No
  // gain appears anywhere in this: it is the force balance.
  const double area = vehicle_.referenceArea;
  if (area <= 0.0 || state.mass <= 0.0) return geometry_.bestGlideAoa;

  const double g = nav::gravity(planet_, state.radius);

  // Aerodynamics: airspeed. The vehicle's coefficients know nothing about the
  // ground.
  const double mach = state.mach;

  const double ld = std::max(vehicle_.aero.liftToDrag(mach, geometry_.bestGlideAoa), 0.5);
  const double shape =
      std::cos(bank) * std::cos(state.fpa) - std::sin(state.fpa) / ld;
  if (std::fabs(shape) < 0.1) return geometry_.bestGlideAoa;

  double lift = state.mass * (verticalAccel + g) / shape;

  // Never ask for more than the design load factor, whatever the geometry says.
  const double g0 = planet_.meanRadius > 0.0
                        ? planet_.mu / (planet_.meanRadius * planet_.meanRadius)
                        : 9.81;
  if (vehicle_.maxLoadFactor > 0.0) {
    lift = std::clamp(lift, 0.0, vehicle_.maxLoadFactor * state.mass * g0);
  }

  const double dynamicPressure = std::max(state.dynPressure, 1.0);
  const double cl = lift / (dynamicPressure * area);
  return vehicle_.aero.aoaForLift(mach, cl);
}

Command TaemTerminal::update(const VehicleState &state, const nav::NavSolution &navSolution,
                             const Target &target, double dt) {
  (void)navSolution;

  Command command;
  command.valid = true;

  const RunwayFrame frame = runwayFrame(state, target);
  const double heightAboveRunway = state.altitude - target.elevation;

  // Ground speed for the geometry: turn radius, lateral rate, range and energy
  // are all statements about motion over the ground.
  const double speed = std::max(state.groundSpeed, kMinSpeed);
  const double g0 = planet_.meanRadius > 0.0
                        ? planet_.mu / (planet_.meanRadius * planet_.meanRadius)
                        : 9.81;

  double turnAngle = 0.0;
  double turnRadius = geometry_.hacRadius;
  const double predicted = predictedRange(frame, state, turnAngle, turnRadius);

  const double centreX = -geometry_.finalDistance;
  const double centreY = hacSide_ * geometry_.hacRadius;
  const double toCentreX = centreX - frame.x;
  const double toCentreY = centreY - frame.y;
  const double distanceToCentre = std::sqrt(toCentreX * toCentreX + toCentreY * toCentreY);

  // --- energy state ---------------------------------------------------------
  const double energy = heightAboveRunway + speed * speed / (2.0 * g0);
  const double energyRef = referenceEnergy(predicted);

  // Bounds: how much the approach can still spend, and how much it can still
  // stretch. Spending is the extra drag of the speedbrake over the run home;
  // stretching is the range gained by flying clean instead of braked.
  const double brakeCd = vehicle_.referenceArea > 0.0
                             ? vehicle_.speedbrakeDragArea / vehicle_.referenceArea
                             : 0.0;
  const double sound = planet_.speedOfSoundSL > 0.0 ? planet_.speedOfSoundSL : 340.0;
  const double cdClean =
      vehicle_.aero.drag(speed / sound, geometry_.bestGlideAoa);
  const double spendFraction = cdClean > 0.0 ? brakeCd / (cdClean + brakeCd) : 0.2;
  const double energyBand = spendFraction * predicted * std::tan(geometry_.outerGlideSlope);

  terminal_.predictedRange = predicted;
  terminal_.referenceEnergy = energyRef;
  terminal_.energyError = energy - energyRef;
  terminal_.maxEnergy = energyRef + energyBand;
  terminal_.minEnergy = energyRef - energyBand;
  terminal_.energyHigh = energy > terminal_.maxEnergy;
  terminal_.energyLow = energy < terminal_.minEnergy;
  terminal_.turnAngle = turnAngle;
  terminal_.turnRadius = turnRadius;
  terminal_.lateralError = frame.y;

  // --- leg sequencing -------------------------------------------------------
  if (leg_ == Leg::Acquire || leg_ == Leg::STurn) {
    // S-turn only for an energy excess the spiral cannot absorb, section 3.12.
    leg_ = terminal_.energyHigh ? Leg::STurn : Leg::Acquire;
    if (distanceToCentre < kTurnEntryMargin * turnRadius && !terminal_.energyHigh) {
      leg_ = Leg::HacTurn;
    }
  }
  if (leg_ == Leg::HacTurn) {
    if (std::fabs(frame.headingError) < 0.15 && frame.x < 0.0 &&
        std::fabs(frame.y) < 0.25 * geometry_.hacRadius) {
      leg_ = Leg::Prefinal;
      phase_ = Phase::Approach;
    }
  }
  if (leg_ == Leg::Prefinal && heightAboveRunway <= geometry_.flareAltitude) {
    leg_ = Leg::Flare;
  }
  if (state.onGround || heightAboveRunway <= 0.5) {
    if (leg_ != Leg::Rollout && leg_ != Leg::Stopped) {
      leg_ = Leg::Rollout;
      phase_ = Phase::Rollout;
    }
    if (speed < 1.0) {
      leg_ = Leg::Stopped;
      stopped_ = true;
      phase_ = Phase::Complete;
    }
  }

  // --- vertical channel -----------------------------------------------------
  const double href = referenceAltitude(predicted);
  const double hdotRef = referenceAltitudeRate(predicted, speed);
  const double hdot = speed * std::sin(state.fpa);

  terminal_.referenceAltitude = href;
  terminal_.altitudeError = heightAboveRunway - href;

  // Nominal command is on altitude. The energy bounds produce alternative
  // commands of the same form, and the median picks whichever is binding: the
  // altitude command while inside the corridor, the violated bound outside it,
  // with no mode switch. Section 3.1.
  const double nominal = verticalCommand(href - heightAboveRunway, hdotRef - hdot);
  const double upper = verticalCommand(terminal_.maxEnergy - energy, hdotRef - hdot);
  const double lower = verticalCommand(terminal_.minEnergy - energy, hdotRef - hdot);
  const double verticalAccel = median(nominal, upper, lower);

  terminal_.limiter = verticalAccel == nominal  ? "ALT"
                      : verticalAccel == upper  ? "E MAX"
                                                : "E MIN";

  // --- lateral channel ------------------------------------------------------
  double bankLimitFraction = kBankLimitAcquire;
  double bank = 0.0;

  switch (leg_) {
    case Leg::STurn: {
      // Away from the alignment path at the limit until the energy comes down.
      bankLimitFraction = kBankLimitSTurn;
      bank = -hacSide_ * bankLimitFraction * vehicle_.maxBankAngle;
      break;
    }
    case Leg::Acquire: {
      // Proportional to the heading error to the spiral tangent. The gain is
      // dimensionless, so the time constant follows from this vehicle's speed.
      bankLimitFraction = kBankLimitAcquire;
      const double bearingToCentre = target.heading + std::atan2(toCentreY, toCentreX);
      const double tangentOffset =
          std::asin(std::clamp(turnRadius / std::max(distanceToCentre, turnRadius), -1.0, 1.0));
      const double desired = bearingToCentre + hacSide_ * tangentOffset;
      const double headingError = nav::wrapPi(desired - state.heading);
      bank = kAcquireHeadingGain * headingError;
      break;
    }
    case Leg::HacTurn: {
      // Radius and radius rate against the spiral, plus the centrifugal feed
      // forward that holds the turn once established. Section 3.12.
      bankLimitFraction = kBankLimitTurn;
      const double radiusError = distanceToCentre - turnRadius;

      // Radial rate: the component of velocity along the outward radial.
      const double radialX = (frame.x - centreX) / std::max(distanceToCentre, 1.0);
      const double radialY = (frame.y - centreY) / std::max(distanceToCentre, 1.0);
      const double velocityX = speed * std::cos(frame.headingError);
      const double velocityY = speed * std::sin(frame.headingError);
      const double radiusRate = velocityX * radialX + velocityY * radialY;

      // Feed forward: the bank that holds this radius at this speed.
      const double holdingBank = std::atan(speed * speed / (g0 * std::max(turnRadius, 1.0)));

      // Second order on the radius error, overdamped as the document specifies.
      const double wn = speed > 0.0 ? std::sqrt(g0 / std::max(turnRadius, 1.0)) : 0.1;
      const double correction =
          (wn * wn * radiusError + 2.0 * kTurnDamping * wn * radiusRate) / g0;

      bank = -hacSide_ * (holdingBank + correction);
      break;
    }
    case Leg::Prefinal:
    case Leg::Flare: {
      // Lateral offset and its rate against the extended centreline.
      bankLimitFraction = kBankLimitPrefinal;
      const double lateralRate = speed * std::sin(frame.headingError);
      const double scale = std::max(geometry_.hacRadius, 1.0);
      bank = -(kPrefinalOffsetGain * frame.y / scale + kPrefinalRateGain * lateralRate / speed);
      break;
    }
    case Leg::Rollout:
    case Leg::Stopped:
      bank = 0.0;
      break;
  }

  double bankLimit = bankLimitFraction * vehicle_.maxBankAngle;

  // Near the ground the binding limit is not the guidance phase but the
  // wingtip. Blend to the geometric clearance limit over the last wingspan
  // of altitude, so the constraint arrives before it is needed rather than
  // as a step at touchdown.
  if (vehicle_.maxLandingBank > 0.0) {
    const double blendHeight = std::max(geometry_.flareAltitude, 1.0);
    const double f = std::clamp(heightAboveRunway / blendHeight, 0.0, 1.0);
    const double groundLimit = vehicle_.maxLandingBank;
    bankLimit = std::min(bankLimit, groundLimit + f * (bankLimit - groundLimit));
  }
  command.bank = std::clamp(bank, -bankLimit, bankLimit);

  // --- attitude and speedbrake ---------------------------------------------
  if (leg_ == Leg::Rollout || leg_ == Leg::Stopped) {
    command.aoa = 0.0;
    command.speedbrake = 1.0;
    command.gearDown = true;
    speedbrakeIntegral_ = 0.0;
  } else {
    command.aoa = aoaForVerticalAccel(state, verticalAccel, command.bank);

    // Pitch attitude is roughly the angle of attack plus the flight path
    // angle. Near the ground it must stay below the tail strike limit, and
    // the flare is exactly where the guidance would otherwise ask for the
    // most attitude it can get.
    if (vehicle_.maxLandingPitch > 0.0 && heightAboveRunway <= geometry_.flareAltitude) {
      const double pitchAllowance = vehicle_.maxLandingPitch - state.fpa;
      command.aoa = std::min(command.aoa, std::max(pitchAllowance, 0.0));
    }

    // Speedbrake: proportional plus integral on dynamic pressure error,
    // section 3.11. Dynamic pressure rather than airspeed because it is what
    // the vehicle actually feels, and the reference follows the approach speed.
    const double qRef = std::max(geometry_.referenceDynPressure, 1.0);
    const double qError = (state.dynPressure - qRef) / qRef;
    speedbrakeIntegral_ =
        std::clamp(speedbrakeIntegral_ + kSpeedbrakeIntegral * qError * dt, -1.0, 1.0);
    command.speedbrake =
        std::clamp(kSpeedbrakeProportional * qError + speedbrakeIntegral_, 0.0, 1.0);
    command.gearDown = heightAboveRunway <= vehicle_.gearDownAltitude;
  }

  diagnostics_.reference = href;
  diagnostics_.actual = heightAboveRunway;
  diagnostics_.error = terminal_.altitudeError;
  diagnostics_.altitudeError = terminal_.altitudeError;
  diagnostics_.lateralError = frame.y;
  diagnostics_.energyMargin = terminal_.energyError;
  diagnostics_.onHac = leg_ == Leg::HacTurn || leg_ == Leg::Acquire;
  diagnostics_.regulatedQuantity = legName(leg_);
  return command;
}

bool TaemTerminal::finished(const VehicleState &state) const {
  (void)state;
  return stopped_;
}

}  // namespace terminal
}  // namespace deorb

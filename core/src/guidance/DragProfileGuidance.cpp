#include "deorb/core/guidance/DragProfileGuidance.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace deorb {
namespace guidance {

namespace {

// Below this there is not enough measured drag for the ratio in the bank
// solution to mean anything.
constexpr double kMinDrag = 1e-3;  // [m/s^2]

}  // namespace

bool DragProfileGuidance::configure(const VehicleProfile &profile, const PlanetModel &planet,
                                    std::string &error) {
  std::vector<std::string> missing;
  if (!profile.validate(missing)) {
    error = "profile incomplete: " + missing.front();
    return false;
  }
  if (planet.scaleHeight <= 0.0) {
    // The reference altitude rate is derived from the exponential atmosphere.
    // Without a scale height the controller has no vertical reference at all,
    // and would fly on the drag error alone.
    error = "planet has no atmosphere scale height";
    return false;
  }

  vehicle_ = profile;
  planet_ = planet;
  params_ = profile.guidance;
  reference_.configure(params_, planet, profile);
  error.clear();
  return true;
}

void DragProfileGuidance::reset(const VehicleState &state,
                                const nav::NavSolution &navSolution) {
  phase_ = Phase::Preentry;
  started_ = false;
  commandedBank_ = 0.0;
  reference_.setScale(1.0);

  // Start banked towards the target rather than away from it. Getting this
  // backwards costs a reversal at the worst possible moment, right at entry
  // where the deadband is widest.
  bankSign_ = navSolution.azimuthError > 0.0 ? -1 : 1;

  diagnostics_ = Diagnostics{};
  diagnostics_.regulatedQuantity = "DRAG";
  (void)state;
}

double DragProfileGuidance::commandedAoa(double mach) const {
  const double sound = planet_.speedOfSoundSL > 0.0 ? planet_.speedOfSoundSL : 1.0;
  const double taemMach = params_.taemVelocity / sound;
  const double startMach = vehicle_.entryAoaEndMach;

  if (mach >= startMach) return vehicle_.entryAoa;
  if (mach <= taemMach || startMach <= taemMach) return vehicle_.taemAoa;

  const double f = (mach - taemMach) / (startMach - taemMach);
  return vehicle_.taemAoa + f * (vehicle_.entryAoa - vehicle_.taemAoa);
}

void DragProfileGuidance::updateBankSign(const VehicleState &state,
                                         const nav::NavSolution &navSolution) {
  // The deadband schedules on ground speed: it is about how much ground
  // track is left to correct in, not about aerodynamics.
  const double deadband = params_.azimuthDeadband(state.groundSpeed);

  // Positive bank puts the right wing down and turns the vehicle right, which
  // increases the heading and therefore increases the azimuth error. So an
  // error to one side is corrected by banking to the other.
  if (navSolution.azimuthError > deadband) {
    bankSign_ = -1;
  } else if (navSolution.azimuthError < -deadband) {
    bankSign_ = 1;
  }
  // Inside the deadband the sign is held. That is the whole point: reversing on
  // every zero crossing would spend RCS propellant and shake the vehicle for no
  // guidance benefit.

  diagnostics_.bankSign = bankSign_;
  diagnostics_.lateralReversalPending = std::fabs(navSolution.azimuthError) > deadband;
}

Command DragProfileGuidance::update(const VehicleState &state,
                                    const nav::NavSolution &navSolution, const Target &target,
                                    double dt) {
  (void)target;
  Command command;
  command.aoa = commandedAoa(state.mach);

  // Preentry is open loop. There is no useful aerodynamic force yet, so the
  // vehicle holds the entry attitude and waits.
  if (!started_) {
    if (state.dragAccel < params_.preentryDragThreshold) {
      phase_ = Phase::Preentry;
      command.bank = 0.0;
      command.valid = true;
      diagnostics_.reference = 0.0;
      diagnostics_.actual = state.dragAccel;
      diagnostics_.error = 0.0;
      return command;
    }
    started_ = true;
  }

  const double radius = state.radius;

  // Ground speed parameterises the profile, because the profile is a statement
  // about range against velocity and range is measured over the ground.
  const double speed = std::max(state.groundSpeed, 1.0);

  // The reference needs mass, attitude and Mach. Mach comes from the airspeed,
  // which is the only velocity the aerodynamics know about.
  reference_.setFlightCondition(state.mass, command.aoa, state.mach);

  // Range control. The terminal phase consumes ground range of its own between
  // the terminal interface and touchdown, so the entry aims to arrive with that
  // much still to fly rather than with none.
  const double entryRangeToGo = navSolution.rangeToGo - terminalRange_;
  bool clamped = false;
  const double wantedScale = reference_.scaleForRange(entryRangeToGo, speed, radius, clamped);
  const double scaleStep = params_.profileScaleRate * std::max(dt, 0.0);
  const double scaleDelta = std::clamp(wantedScale - reference_.scale(), -scaleStep, scaleStep);
  reference_.setScale(reference_.scale() + scaleDelta);

  const double dragRef = reference_.drag(speed, radius);
  const double altRateRef = reference_.altitudeRate(speed, radius);
  const double altAccelRef = reference_.altitudeAccel(speed, radius);

  phase_ = reference_.phaseForVelocity(speed);

  // Vertical force balance along the reference: the vertical component of lift
  // has to make up gravity less the centrifugal term, plus whatever vertical
  // acceleration the reference itself calls for.
  const double g = nav::gravity(planet_, radius);
  const double centrifugal = radius > 0.0 ? speed * speed / radius : 0.0;
  const double verticalDemand = g - centrifugal + altAccelRef;
  const double ldCosRef = dragRef > kMinDrag ? verticalDemand / dragRef : 0.0;

  // Feedback on what the vehicle is actually feeling. Closing the loop on
  // measured drag rather than predicted drag is the entire point of the method:
  // it absorbs atmosphere and vehicle errors the reference knows nothing about.
  const double dragError = state.dragAccel - dragRef;
  const double altRate = navSolution.altitudeRate;
  const double altRateError = altRate - altRateRef;

  // Both error terms subtract vertical lift when the vehicle is high on the
  // profile, and both gains are positive.
  //
  // Drag below reference means the vehicle is in air that is too thin, so it
  // has to come down: less vertical lift. dragError is negative there, so the
  // term is added.
  //
  // Altitude rate above reference means it is climbing relative to plan, which
  // again calls for less vertical lift. altRateError is positive there, so that
  // term is subtracted. Adding it instead drives the vehicle further above the
  // profile, which is a stable-looking sign error: the vehicle balloons, drag
  // collapses, and the range control saturates trying to compensate.
  const double ldCosCmd =
      ldCosRef + params_.dragGain * dragError - params_.altRateGain * altRateError;

  // Convert the vertical lift-to-drag demand into a bank angle using the
  // lift-to-drag ratio the vehicle actually has at this Mach and attitude.
  const double ldAvailable =
      vehicle_.aero.liftToDrag(state.mach, command.aoa);
  double cosBank = 1.0;
  if (ldAvailable > 1e-6) cosBank = ldCosCmd / ldAvailable;
  cosBank = std::clamp(cosBank, std::cos(vehicle_.maxBankAngle), 1.0);
  const double bankMagnitude = std::acos(cosBank);

  updateBankSign(state, navSolution);

  // Rate limit towards the demand. The vehicle has ample roll authority, so
  // this limit is about smoothness and propellant, not about capability.
  const double target_ = bankSign_ * bankMagnitude;
  const double maxStep = vehicle_.maxBankRate * std::max(dt, 0.0);
  const double delta = target_ - commandedBank_;
  commandedBank_ += std::clamp(delta, -maxStep, maxStep);

  command.bank = commandedBank_;
  command.speedbrake = 0.0;
  command.gearDown = false;
  command.valid = true;

  diagnostics_.reference = dragRef;
  diagnostics_.actual = state.dragAccel;
  diagnostics_.error = dragError;
  diagnostics_.commandedBankMagnitude = bankMagnitude;
  diagnostics_.rangeError =
      reference_.predictedRange(speed, params_.taemVelocity, radius) - entryRangeToGo;
  return command;
}

bool DragProfileGuidance::handover(const VehicleState &state,
                                   const nav::NavSolution &navSolution) const {
  (void)navSolution;
  return started_ && state.groundSpeed <= params_.taemVelocity;
}

}  // namespace guidance
}  // namespace deorb

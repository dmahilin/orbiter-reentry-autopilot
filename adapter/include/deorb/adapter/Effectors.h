// Turning the core's demands into control inputs on an Orbiter vessel.
//
// The core states what it wants: a bank angle, an angle of attack, a speedbrake
// setting, a throttle, gear up or down. Nothing in the Orbiter API accepts any
// of those directly. Every path a plugin has is either a MOMENT, through an
// aerodynamic control surface whose torque scales with dynamic pressure, or a
// THRUST LEVEL, through the attitude jets. The two calls that do set an
// orientation, SetGlobalOrientation and SetRotationMatrix, overwrite the
// rotation matrix instantaneously with no dynamics; they are state teleports,
// and using them would produce beautiful trajectories that prove nothing.
//
// So this layer closes the attitude loops the API does not provide. Two nested
// loops per axis: the outer one turns an angle error into a rate demand, the
// inner one turns a rate error into a torque demand, and the torque is split
// between the aerodynamic surfaces and the reaction jets according to what each
// can supply at the current dynamic pressure.
//
// There is no tuned gain in here, and that is deliberate rather than fortunate.
// Everything follows from two measured quantities: the angular acceleration the
// axis can produce, and the error at which the loop is declared full scale.
//
// The outer loop asks for a rate that is a straight line 0.5 wn e near the
// target, crossing over to a stopping parabola sqrt(a |e|) far from it, so a
// small error is answered smoothly and a large one is answered as fast as the
// axis can still stop from. wn = sqrt(a / e_sat), bounded by the sample rate so
// a loop taken faster than the step can carry does not oscillate at a period of
// a few frames. The inner loop is rate feedback and an integral standing on the
// ANGLE, confined to the linear band and bounded to half the axis authority.
//
// This paragraph has been wrong twice. It described a bare w = sqrt(2 a |error|)
// capped by the vehicle's roll rate limit, and neither survives: the crossover
// to a linear branch was added when the parabola chattered near zero, and
// max_bank_rate_dps is a guidance-level limit on the commanded bank ANGLE that
// this file has never read.
//
// The speedbrake and the landing gear are different in kind. The stock
// DeltaGlider implements them in its own vessel class and the generic VESSEL
// interface cannot reach them, so they are driven through SendBufferedKey,
// which is a member of VESSEL and therefore available from a plugin holding a
// plain pointer. The airbrake is a three position control, not a continuous
// one, so the continuous demand has to be quantised before it is sent.

#ifndef DEORB_ADAPTER_EFFECTORS_H
#define DEORB_ADAPTER_EFFECTORS_H

#include "deorb/core/Types.h"
#include "deorb/core/VehicleProfile.h"

class VESSEL;

namespace deorb {
namespace adapter {

// What the layer did this step, for the display and for the harness. A
// controller whose saturation cannot be seen is a controller that cannot be
// scored.
struct EffectorState {
  double bankError = 0.0;      // commanded minus achieved [rad]
  double aoaError = 0.0;       // [rad]

  // The burn's pointing error, whole and by axis. Recording only the pitch
  // component hid a yaw axis that was sitting on its stop: the loop looked
  // settled because the number being watched was settled.
  double yawError = 0.0;       // [rad]
  double pointingError = 0.0;  // total angle between thrust axis and demand [rad]
  double pitchAuthority = 0.0; // fraction of the pitch authority in use, 1 is saturated
  double rollRateDemand = 0.0; // [rad/s]

  // The pitch loop's own working, because three successive guesses at why it
  // oscillates were all wrong and none of them could be checked from outside.
  //
  // At 16 kPa on the final approach it holds a 0.82 Hz limit cycle of plus or
  // minus three quarters of a degree with the elevator on both stops and the
  // jets reaching 0.997, while the commanded attitude sits perfectly still. The
  // proportional term at that error is 0.068 rad/s2 and the rate term about
  // 0.26, against 1.015 available - so something else is carrying the demand to
  // the stops, and from the recording as it stands it is impossible to say what.
  double pitchDemand = 0.0;      // commanded angular acceleration [rad/s^2]
  // The same three for ROLL. The pitch axis has had them since the day a pitch
  // problem had to be diagnosed, and the roll axis has never had any of them -
  // which is why the entry of 2026-08-31 held 41 degrees of bank against a
  // wings-level command for ten minutes and the recording could not say why.
  // The integral was the answer and the integral was the one number missing.
  double rollAvail = 0.0;        // what the axis can produce [rad/s^2]
  double rollIntegral = 0.0;     // the integrator's state
  double rollRate = 0.0;         // measured body rate about the roll axis [rad/s]

  double pitchAvail = 0.0;       // what the axis can produce [rad/s^2]
  double pitchIntegral = 0.0;    // the integrator's state
  double pitchRate = 0.0;        // measured body rate [rad/s]
  // The magnitude of the whole angular velocity, not one axis of it.
  //
  // Added because pointingError turned out to be unusable as a "is the vehicle
  // slewing" signal: it is the total attitude error including bank, so a glide
  // held steadily at fifty degrees of bank reports fifty degrees of pointing
  // error for ever. Measured on the terminal-area scenario of 2026-08-29, its
  // median was 49.5 degrees in steady flight.
  double angularRate = 0.0;      // [rad/s]
  double pitchAeroShare = 0.0;   // aerodynamic moment as a fraction of the total

  double aileron = 0.0;   // level actually written, -1..+1
  double elevator = 0.0;
  double rudder = 0.0;
  double rcsRoll = 0.0;   // -1..+1
  double rcsPitch = 0.0;
  double rcsYaw = 0.0;
  // The wheel brake as written to the vessel. It was the one effector commanded
  // outside the ground branch and the one with no column in the recording, so
  // three rollout analyses had to reason about it from the deceleration.
  double wheelBrake = 0.0;
  double throttle = 0.0;

  int speedbrakeNotch = 0;  // 0, 1 or 2 on a three position brake
  bool gearDown = false;

  bool rollSaturated = false;
  bool pitchSaturated = false;
};

class Effectors {
 public:
  // Applies a command to a vessel. Does nothing at all when the command is not
  // valid, which is how the core says "do not touch the controls".
  void apply(VESSEL *vessel, const VehicleProfile &profile, const VehicleState &state,
             const Command &command, double dt);

  // Returns every surface and jet to neutral and stops the engines. Called when
  // the autopilot is disengaged, so it never leaves a deflection behind.
  void release(VESSEL *vessel);

  const EffectorState &state() const { return state_; }

 private:
  // Torque available about one axis from the aerodynamic surfaces and from the
  // reaction jets, at this dynamic pressure. Both come from the profile.

  // Rate that arrives at the target with the rate back to zero, capped by the
  // vehicle's own limit. Pure kinematics, no gain.
  // Angular acceleration demand for one axis: a damped second order response,
  // saturating against what the axis can actually produce.
  //
  // What this replaced asked for the minimum time approach, the rate that
  // arrives with the rate already at zero, and then demanded whatever torque
  // removed the rate error within one step. That has no damping term at all,
  // so near the target it asked for full deflection to correct hundredths of a
  // degree, alternating sign every step: the ailerons stood at full travel and
  // the jets fired continuously while the vehicle was already pointed.


  // Running integral for one axis, so a steady moment does not leave a steady
  // error. Held outside axisDemand because the caller owns it across steps.
  //
  // It used to say the integral was kept away from vacuum, on the argument that
  // there is no steady aerodynamic moment there and an integrator driving jets
  // earns only a limit cycle. That is no longer the design: the integral runs on
  // every axis in every phase, because a retrograde hold turns with the orbit
  // and a moving target leaves a constant lag exactly as an out-of-trim wing
  // does. What keeps it from becoming a limit cycle is not being switched off,
  // it is the band and the authority bound in axisDemand.
  struct AxisIntegral {
    double value = 0.0;  // [rad s]
  };

  // Proportional, derivative and integral, saturating against the axis
  // authority, with the integral frozen while saturated so it cannot wind up
  // against a limit it is not going to move.
  static double axisDemand(double error, double rate, double accel, double dt,
                           AxisIntegral &integral, double saturationError,
                           bool clearOnLargeError);

  // Whether an axis is close enough to leave alone. Applied only where the
  // correction would come from thrusters, since a control surface costs
  // nothing to hold and a jet costs propellant every time it fires.
  // withinDeadband was removed on 2026-08-27. It had no callers anywhere in the
  // project, and it carried a second statement of the loop bandwidth that the
  // sampling bound would have left disagreeing with the one the loop runs at.
  // Dead code that describes a live quantity is how flareAltitude cost a day.

  // Points the vehicle's thrust axis along a direction given in the planet
  // fixed frame, on the reaction jets alone. Used for the deorbit burn, where
  // there is no air and therefore no aerodynamic angle to command instead.
  void holdAttitude(VESSEL *vessel, const VehicleProfile &profile,
                       const VehicleState &state, const Command &command, double dt);

  // One integrator per aerodynamic axis. Reset with the rest of the state when
  // the autopilot lets go of the vehicle.
  // Rudder as applied on the ground, which is currently always zero.
  //
  // It was bounded to a quarter of travel and rate limited, and the comment
  // still said so after both were removed. Neither helped: the vehicle departed
  // the runway identically with every control at zero, and the departure turned
  // out to be the wheel brakes. Kept as a member because ground steering is
  // still to be written as its own loop, sized for a vehicle on wheels rather
  // than one in flight, and this is where its output will land.
  double groundRudder_ = 0.0;

  // The levels actually written to the vessel this step, kept so the recording
  // states what was commanded to the hardware rather than what was computed on
  // the way to deciding it.
  double appliedAileron_ = 0.0;
  double appliedElevator_ = 0.0;
  double appliedRudder_ = 0.0;
  double appliedRcsPitch_ = 0.0;
  double appliedRcsYaw_ = 0.0;
  double appliedRcsRoll_ = 0.0;
  double appliedWheelBrake_ = 0.0;

  // Said once. A non-finite command repeats every step until whatever produced
  // it is fixed, and a log line per step buries the one that matters.
  bool reportedNonFinite_ = false;

  AxisIntegral rollIntegral_;
  AxisIntegral pitchIntegral_;
  AxisIntegral yawIntegral_;

  // Separate from the aerodynamic ones. The burn and the glide are different
  // problems with different authority, and carrying one's accumulated error
  // into the other at handover would be a bump nobody commanded.

  EffectorState state_;

  // Three position airbrake, so the demand has to be quantised and the notch
  // remembered: each keypress moves one notch and there is no way to ask for a
  // position directly.
  // The speedbrake is a keystroke toggle with no readback, exactly like the
  // gear, so its position has to be tracked - and unlike the gear it CANNOT be
  // assumed. A vehicle handed over by a pilot may have it anywhere, and this
  // believed zero from the compile-time initialiser and never asked. Reported by
  // the owner on 2026-09-01: engaging the autopilot does not check the current
  // speedbrake and it may already be out.
  //
  // There is nothing to read, so the state is MADE known instead: on the first
  // command of an engagement the effectors drive it fully retracted, which takes
  // at most kSpeedbrakeNotches presses of the retract key and is correct from
  // any starting position. After that the belief is true by construction.
  int speedbrakeNotch_ = 0;
  bool speedbrakeKnown_ = false;
  int speedbrakeShutPresses_ = 0;
  double speedbrakeShutTimer_ = 0.0;
  bool gearDown_ = false;
  bool gearKnown_ = false;
};

}  // namespace adapter
}  // namespace deorb

#endif  // DEORB_ADAPTER_EFFECTORS_H

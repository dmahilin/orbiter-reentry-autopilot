// Tunable guidance parameters, read from the [guidance] section of the vehicle
// profile.
//
// These live in the text file rather than in the code for two reasons. A user
// adding a vehicle must be able to retune without a compiler, and the batch
// harness optimises gains by rewriting this file and re-flying, which is only
// possible if nothing here is baked into the binary.
//
// Every gain is a placeholder until it has been flown and scored. The shipped
// profile marks them CANDIDATE.

#ifndef DEORB_CORE_GUIDANCEPARAMS_H
#define DEORB_CORE_GUIDANCEPARAMS_H

#include <string>
#include <vector>

namespace deorb {

struct GuidanceParams {
  // Entry interface. Closed-loop drag control starts when the measured drag
  // acceleration exceeds this; below it there is not enough aerodynamic force
  // to steer with and the vehicle simply holds attitude.
  double preentryDragThreshold = 0.0;  // key: preentry_drag_threshold [m/s^2]

  // Temperature control segment: reference drag quadratic in velocity, in two
  // segments meeting at the breakpoint. For a vehicle with no thermal model the
  // binding constraint is dynamic pressure and wing load rather than heat rate,
  // but the segment shape and the controller are the same.
  double tempC0 = 0.0;  // key: temp_c0, drag at zero velocity [m/s^2]
  double tempC1 = 0.0;  // key: temp_c1 [1/s]
  double tempC2 = 0.0;  // key: temp_c2 [1/m]
  double tempBreakVelocity = 0.0;  // key: temp_break_velocity [m/s]
  double tempD0 = 0.0;             // key: temp_d0, second segment [m/s^2]
  double tempD1 = 0.0;             // key: temp_d1 [1/s]
  double tempD2 = 0.0;             // key: temp_d2 [1/m]
  double tempEndVelocity = 0.0;    // key: temp_end_velocity [m/s]

  // Equilibrium glide: the reference is the drag that holds a constant flight
  // path angle at this value of (L/D) cos(bank).
  double equilibriumLdCos = 0.0;   // key: equilibrium_ld_cos
  double constantDragLevel = 0.0;  // key: constant_drag_level [m/s^2]
  double transitionVelocity = 0.0; // key: transition_velocity [m/s]

  // Terminal area energy management interface.
  double taemVelocity = 0.0;  // key: taem_velocity [m/s]
  double taemDrag = 0.0;      // key: taem_drag [m/s^2]

  // Ground range the terminal phase consumes between the terminal interface and
  // touchdown. Range control aims to arrive at the interface with this much
  // still to fly, not with none: an entry that puts the vehicle over the runway
  // at terminal interface speed has overshot by exactly this distance.
  double taemRange = 0.0;  // key: taem_range [m]

  // Drag controller. The commanded vertical lift-to-drag ratio is the reference
  // value plus these gains acting on the drag error and the altitude rate error.
  double dragGain = 0.0;     // key: drag_gain [s^2/m]
  double altRateGain = 0.0;  // key: altrate_gain [s/m]

  // Lateral logic. Bank sign flips when the azimuth error leaves a deadband
  // that narrows as the vehicle slows. Kept strictly separate from the bank
  // magnitude loop above.
  double azimuthDeadbandHigh = 0.0;  // key: azimuth_deadband_high_deg
  double azimuthDeadbandLow = 0.0;   // key: azimuth_deadband_low_deg
  double azimuthDeadbandHighV = 0.0; // key: azimuth_deadband_high_velocity [m/s]
  double azimuthDeadbandLowV = 0.0;  // key: azimuth_deadband_low_velocity [m/s]

  // Range control clamps how far the reference profile may be scaled. A profile
  // scaled without limit will happily ask for drag the vehicle cannot produce
  // or cannot survive.
  double minProfileScale = 0.0;  // key: min_profile_scale
  double maxProfileScale = 0.0;  // key: max_profile_scale

  // How fast range control may move the profile scale, per second. Range
  // control is an outer loop and has to be slower than the drag loop it drives.
  // Allowing it to jump means it slams to the scale limit during preentry,
  // while the vehicle is still too high to produce any drag at all, and the
  // vehicle then arrives in dense air chasing a reference far above what it
  // needs, which shows up as a large overshoot on the first drag peak.
  double profileScaleRate = 0.0;  // key: profile_scale_rate [1/s]

  // How much of the theoretical crossrange bound the deorbit targeting is
  // allowed to use. The bound assumes one ideal reversal at the midpoint; the
  // lateral loop flies several smaller ones and each costs energy, so aiming at
  // the edge of the bound would produce entries the lateral loop cannot save.
  double crossrangeMargin = 0.0;  // key: crossrange_margin

  // Azimuth error deadband at a given velocity, linearly interpolated between
  // the two breakpoints and clamped outside them.
  double azimuthDeadband(double speed) const;

  bool validate(std::vector<std::string> &missing) const;
};

}  // namespace deorb

#endif  // DEORB_CORE_GUIDANCEPARAMS_H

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

  // Where the reference sits between the two limits the vehicle sets for
  // itself: 0 puts it on the equilibrium glide drag, the least it can usefully
  // fly, and 1 puts it on the load factor and dynamic pressure ceiling, the
  // most it is allowed. This is the only shape parameter there is.
  //
  // It replaced two hand-fitted quadratics and four velocity breakpoints. Those
  // were chosen by picking a peak deceleration and drawing a curve through it,
  // which made every range prediction downstream a consequence of that choice
  // rather than of the vehicle, and left anyone adding a new vehicle with three
  // numbers to guess.
  double profileAggressiveness = 0.0;  // key: profile_aggressiveness

  // Terminal area energy management interface, as a MACH NUMBER.
  //
  // It was a speed, 700 m/s, which is Mach 2.3 near 20 km. Set to Mach 4 by the
  // owner on 2026-09-01 and expressed in Mach because that is the quantity the
  // handover is actually about: what the air is doing to the vehicle, not how
  // fast it is going over the ground. One number now governs both the bottom of
  // the drag profile's validity and the moment the planned route takes command,
  // which used to be two different places 6.7 Mach apart.
  double taemMach = 0.0;  // key: taem_mach
  double taemDrag = 0.0;      // key: taem_drag [m/s^2]


  // Drag controller. The commanded vertical lift-to-drag ratio is the reference
  // value plus these gains acting on the drag error and the altitude rate error.
  double dragGain = 0.0;     // key: drag_gain [s^2/m]
  double altRateGain = 0.0;  // key: altrate_gain [s/m]

  // Lateral logic. Bank sign flips when the azimuth error leaves a deadband
  // that narrows as the vehicle slows. Kept strictly separate from the bank
  // magnitude loop above.
  // Half width of the lateral corridor the entry weaves down, either side of
  // the line to the aim point [m]. Zero falls back to the azimuth deadband.
  //
  // CANDIDATE. The value it starts at is a geometric estimate and not a
  // measurement: at 50 km, with a lateral turn radius of about 6250 km at entry
  // speeds, the half period of the weave is 2*sqrt(2*A*R), which is about five
  // reversals over an entry; the heading never leaves the line by more than
  // sqrt(2A/R) = 7.2 degrees, and the extra ground track is 0.3 per cent. It is
  // to be fixed by flying 30, 50 and 100 km and counting reversals, extra path
  // and the miss at the window.
  double lateralCorridor = 0.0;  // key: lateral_corridor [m]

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

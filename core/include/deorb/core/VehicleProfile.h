// Vehicle profile: everything vehicle-specific the guidance needs, loaded from
// a plain text file so a user can add a vehicle without recompiling and without
// contacting the author (release principle 4).
//
// Every numeric field starts as NaN. Nothing here has a built-in default,
// because a default would be an invented aerodynamic or control value, and
// silently flying on invented data is worse than refusing to engage. validate()
// names the keys that are missing.

#ifndef DEORB_CORE_VEHICLEPROFILE_H
#define DEORB_CORE_VEHICLEPROFILE_H

#include <iosfwd>
#include <string>
#include <vector>

#include "deorb/core/GuidanceParams.h"

namespace deorb {

// Aerodynamic coefficients on a rectangular Mach by angle-of-attack grid.
//
// Two dimensions rather than one because entry guidance changes both: the
// vehicle decelerates from hypersonic to subsonic while the angle of attack
// bleeds off from the entry value to the approach value. A table indexed by
// Mach alone would silently assume one fixed angle of attack.
//
// Outside the measured grid the edge values hold. Extrapolating aerodynamic
// coefficients invents data.
class AeroTable {
 public:
  // Both axes must be strictly ascending and cl/cd must have exactly
  // mach.size() * aoa.size() entries, indexed as aoaIndex * mach.size() +
  // machIndex. Returns false and fills error otherwise.
  bool set(std::vector<double> mach, std::vector<double> aoa, std::vector<double> cl,
           std::vector<double> cd, std::string &error);

  bool empty() const { return mach_.empty() || aoa_.empty(); }

  const std::vector<double> &machAxis() const { return mach_; }
  const std::vector<double> &aoaAxis() const { return aoa_; }

  double lift(double mach, double aoa) const;
  double drag(double mach, double aoa) const;
  double liftToDrag(double mach, double aoa) const;

  // The largest lift coefficient this table holds at this Mach.
  //
  // This is the edge of flight, not a design point. Below the dynamic pressure
  // at which this coefficient carries the weight there is no attitude the
  // vehicle can hold that keeps it up, so it is the only honest place to put a
  // speed floor. It is emphatically not a landing speed: this vehicle lands far
  // above it and nothing may treat the two as the same number.
  double maxLift(double mach) const;

  // The angle of attack that produces a given lift coefficient at this Mach.
  //
  // This is what lets the terminal phase fly a glide slope from physics rather
  // than from a tuned gain: the vertical force balance says how much lift is
  // needed, and this says what attitude produces it. Searches only the part of
  // the table below the lift peak, because above it the curve turns over and
  // the answer stops being unique. Clamps to the searched range.
  double aoaForLift(double mach, double cl) const;

 private:
  double sample(const std::vector<double> &values, double mach, double aoa) const;

  std::vector<double> mach_;
  std::vector<double> aoa_;  // [rad]
  std::vector<double> cl_;
  std::vector<double> cd_;
};

// The dynamic pressure at which an angle of attack stops being holdable,
// against the angle of attack itself.
//
// A single number is not enough, and assuming the limit relaxes as the schedule
// bleeds the attitude off is wrong in the one place it matters. Holding an
// attitude is a balance of moments: the aerodynamic pitching moment on one side,
// the elevator and the pitch jets on the other. The elevator's share scales with
// dynamic pressure exactly as the moment it opposes does, so their difference
// stays a fixed fraction of q and only the jets, whose torque is fixed, decide
// where the balance fails. The limit is therefore
//
//     q_hold(aoa) = T_jets / j(aoa)
//
// with j the part of the moment per pascal the elevator could not reach. Nothing
// aerodynamic has to be known to measure it: in any trimmed sample the jets are
// holding exactly that part, so j is read straight off a recording.
//
// Measured that way the curve is NOT monotonic. It has a minimum where the wing's
// lift coefficient peaks, because that is where the nose-down moment peaks, and
// for this glider that is near twenty degrees - in the middle of the range the
// entry schedule sweeps through. See tools/aoa_limit.py.
class PitchAuthorityTable {
 public:
  // aoa must be strictly ascending [rad] and q the same length [Pa].
  bool set(std::vector<double> aoa, std::vector<double> q, std::string &error);

  bool empty() const { return aoa_.empty(); }

  // Linear between the measured points. Outside them the edge value holds,
  // because extrapolating a control limit invents authority the vehicle may
  // not have.
  double limit(double aoa) const;

  const std::vector<double> &aoaAxis() const { return aoa_; }
  const std::vector<double> &limits() const { return q_; }

 private:
  std::vector<double> aoa_;
  std::vector<double> q_;
};

struct VehicleProfile {
  std::string name;

  // Geometry
  double referenceArea = 0.0;  // wing reference area [m^2], key: reference_area

  // Entry attitude schedule
  double entryAoa = 0.0;         // key: entry_aoa_deg
  double entryAoaEndMach = 0.0;  // key: entry_aoa_end_mach

  // The Mach above which the entry attitude may NOT be reduced, for any reason.
  //
  // A hard floor and not a schedule. The angle of attack on entry is the
  // thermal protection attitude, and nothing in this project models heat, so
  // the limit is stated by the operator rather than computed. Above this Mach
  // the bank is the only lever the guidance has, and it may sit on its
  // wings-level stop with no lateral authority at all - that is the price of
  // the attitude, and it is paid deliberately.
  double entryAoaHoldMach = 0.0;  // key: entry_aoa_hold_mach

  // How much bank authority the attitude is spent to buy, below that Mach.
  //
  // CANDIDATE. The vertical channel commands cos(bank) = required L/D over
  // available L/D and clamps it at one; once clamped there is no bank left to
  // move in either direction and the lateral channel stops existing. This says
  // how far from that stop the reference should be kept, and the attitude comes
  // down only as far as buying it requires.
  //
  // MEASURED on the Habana entry of 2026-08-30: at 40 degrees the reference
  // demanded a vertical lift-to-drag of 2.02 against 1.84 available, and the
  // bank sat at exactly zero from Mach 18.6 to Mach 2.1. Thirty-four degrees at
  // Mach 11 gives 2.35 against a demand of 1.98, which is 33 degrees of bank.
  double entryBankAuthority = 0.0;  // key: entry_bank_authority_deg [rad]
  double taemAoa = 0.0;          // key: taem_aoa_deg

  // Structural envelope
  double maxDynPressure = 0.0;  // key: max_dynamic_pressure [Pa]

  // Lowest dynamic pressure the vehicle is planned to fly at, as a STATED
  // floor alongside the one computed from the lift peak and the bank. The
  // effective floor is the higher of the two, so stating it can only ever
  // tighten the corridor and never open it.
  double minDynPressure = 0.0;  // [Pa]

  // Lowest load factor the guidance may command, n = L/W. Zero is the wing
  // unloaded; below zero the vehicle is pushing DOWN and the attitude needed is
  // below anything this project has measured pitch authority at.
  double minLoadFactor = 0.0;

  // The dynamic pressure at which the vehicle can still HOLD the entry angle of
  // attack, which is a different and much lower limit than the one above.
  //
  // max_dynamic_pressure is a structural figure: past it the vehicle breaks. It
  // says nothing about whether the attitude can be maintained, and for this
  // glider the two are sixty times apart. Above this one the aerodynamic
  // pitching moment at the entry attitude exceeds everything the elevator and
  // the pitch jets can produce together, both go to their stops, and the nose
  // falls to whatever the vehicle trims at on its own.
  double holdDynPressure = 0.0;  // key: hold_dyn_pressure_at_entry_aoa [Pa]

  // The same limit as a curve, section [pitch_authority]. When it is present it
  // supersedes the single number above, which stays because it names the entry
  // attitude's own value and because a profile written before the curve existed
  // must still load.
  PitchAuthorityTable pitchAuthority;
  double maxWingLoad = 0.0;     // key: max_wing_load [N/m^2]
  // The NEGATIVE structural limit, and optional: a profile that does not state
  // it gets zero, which check() reads as "not stated" rather than as a limit of
  // nought. Making it required would fail every existing profile.
  double minWingLoad = 0.0;     // key: min_wing_load [N/m^2], negative

  // How much straight the approach gets beyond the geometric minimum.
  //
  // The final straight is two turn radii - what rolling wings level out of the
  // alignment turn costs - plus this. It was a constant in TaemTerminal until
  // 2026-08-29, which is against this project's own rule that what a vehicle
  // needs belongs in its profile rather than in the code.
  double finalStraightMargin = 2000.0;  // key: final_straight_margin [m]

  // Design limit on total aerodynamic acceleration, in surface gravities.
  // This is not the structural limit above it: it is how hard the vehicle is
  // allowed to be flown, and it binds long before anything breaks. It matters
  // most late in the entry, where the angle of attack has bled off,
  // lift-to-drag is high, and every unit of commanded drag drags several
  // units of lift along with it.
  double maxLoadFactor = 0.0;   // key: max_load_factor [g]
  double maxBankAngle = 0.0;    // key: max_bank_deg
  double maxBankRate = 0.0;     // key: max_bank_rate_dps

  // Roll authority. The effector mapping is configuration, not code: the
  // autopilot emits a bank demand and this decides which effector serves it at
  // a given dynamic pressure. Handover thresholds are vehicle-specific and must
  // be measured, never copied from another vehicle.
  double rcsRollTorque = 0.0;           // key: rcs_roll_torque [N m]
  double rollInertiaPerMass = 0.0;      // key: roll_inertia_per_mass [m^2]
  double aileronRollTorquePerPa = 0.0;  // key: aileron_roll_torque_per_pa

  // The other two aerodynamic axes and the other two jet axes. The roll pair
  // was measured; these are geometric estimates from the vessel's own control
  // surface and thruster definitions, and they are marked CANDIDATE in the
  // profile because the same step response measurement that produced the roll
  // figure has not been run on them.
  double elevatorPitchTorquePerPa = 0.0;  // key: elevator_pitch_torque_per_pa
  double rudderYawTorquePerPa = 0.0;      // key: rudder_yaw_torque_per_pa
  double rcsPitchTorque = 0.0;            // key: rcs_pitch_torque
  double rcsYawTorque = 0.0;              // key: rcs_yaw_torque

  // Rotational inertia and aerodynamic damping, so a trajectory model can carry
  // an attitude that lags its command instead of one that appears instantly.
  //
  // Without these the 3-DOF model takes the commanded angle of attack as a
  // control input and holds it exactly. Measured against Orbiter on 2026-08-25
  // that is optimistic by a factor of two on the final approach: commanded five
  // degrees, achieved two and a half, with the elevator at a third of its travel
  // and the jets idle. The vehicle was not short of authority, it was short of
  // time - the command was moving faster than the airframe could follow.
  //
  // A model that lands and a vehicle that does not is worse than no model.
  double pitchInertiaPerMass = 0.0;  // key: pitch_inertia_per_mass [m^2]
  double yawInertiaPerMass = 0.0;    // key: yaw_inertia_per_mass [m^2]

  // Orbiter defines the angular deceleration from atmospheric friction as
  // a = -w q S_y r, with S_y the cross section projected along the vertical
  // axis. VesselAPI.h:1866-1878.
  double crossSectionY = 0.0;    // key: cross_section_y [m^2]
  double rotDragPitch = 0.0;     // key: rot_drag_pitch
  double rotDragYaw = 0.0;       // key: rot_drag_yaw
  double rotDragRoll = 0.0;      // key: rot_drag_roll

  double effectorHandoverDynP = 0.0;    // key: effector_handover_dynp [Pa]

  // Roll acceleration available from each effector at a given mass and dynamic
  // pressure [rad/s^2]. Returns 0 when the profile lacks the data.
  double rcsRollAccel(double mass) const;
  double aileronRollAccel(double mass, double dynPressure) const;

  // Extra drag areas, referenced to the same free stream dynamic pressure as
  // the aerodynamic table. Divide by referenceArea to get a drag coefficient
  // increment.
  double speedbrakeDragArea = 0.0;  // key: speedbrake_drag_area [m^2]
  double gearDragArea = 0.0;        // key: gear_drag_area [m^2]

  // Rollout, so the 3-DOF model can stop the vehicle instead of ending the run
  // at the moment of touchdown.
  double groundDragArea = 0.0;    // key: ground_drag_area [m^2]
  double wheelBrakeForce = 0.0;   // key: wheel_brake_force [N]
  double rollingFriction = 0.0;   // key: rolling_friction, dimensionless

  // Terminal area. The glide slopes, the heading alignment radius and the flare
  // altitude used to live here as four invented numbers. They are now derived
  // by the terminal phase from the drag polar, the speedbrake area and the turn
  // the vehicle can hold, so only the speeds and one procedural choice remain.
  // Ground contact limits, from the vessel's own touchdown point geometry
  // rather than from judgement. Rotating nose up about the main gear, the
  // first point to reach the ground sets the pitch limit; rolling about the
  // down-going wheel, the first point to reach it sets the bank limit.
  //
  // These bind only near the ground, and they bind hard: the entry bank
  // limit is 90 degrees and the wingtip clearance limit is a quarter of it.
  double maxLandingPitch = 0.0;  // key: max_landing_pitch_deg
  double maxLandingBank = 0.0;   // key: max_landing_bank_deg

  // Operational bank limit for the approach, and the height above the runway
  // at which the guidance starts working down to it.
  //
  // Deliberately not derived. Every other limit in this file is a statement
  // about what the vehicle can do; this one is a statement about what its
  // operator is willing to do near the ground, which is why transport practice
  // holds the base-to-final turn to forty degrees on aircraft whose structure
  // would take far more. It belongs in the profile so a user can change it
  // without touching code, and it is a ceiling on the physical limits rather
  // than a replacement for them.
  double approachBankLimit = 0.0;     // key: approach_bank_limit_deg
  double approachBankAltitude = 0.0;  // key: approach_bank_limit_altitude

  double approachSpeed = 0.0;     // key: approach_speed
  double touchdownSpeed = 0.0;    // key: touchdown_speed

  // Ground speed at which the wheel brakes may be applied, key:
  // wheel_brake_speed.
  //
  // Its own key, because it is its own statement. It used to be taken from
  // touchdownSpeed, which put full braking on at the first sample of the
  // rollout - the vehicle arrives at about 140 m/s and touchdownSpeed is 150 -
  // in the same instant the wheels touched and before any weight had
  // transferred to them. Measured 2026-08-27: 1.5 g of deceleration, sideslip
  // building to 48 degrees, and the vehicle rolled off the runway with every
  // control surface and every jet already at zero.
  //
  // The number is the Orbiter User Manual's, and from the right paragraph. The
  // manual gives two: 150 m/s for a runway circuit, and for a vehicle returning
  // from orbit, "Deploy airbrakes fully. Use wheel brakes at ground speed
  // < 100 m/s". That second one is this case.
  double wheelBrakeSpeed = 0.0;   // key: wheel_brake_speed
  double gearDownAltitude = 0.0;  // key: gear_down_altitude

  // Where the steep glide slope sits between the clean glide and the fully
  // braked one. Zero is the clean glide, one is the braked one, and a half is
  // the midpoint that leaves the speedbrake equal authority in both directions.
  //
  // It is a choice and therefore belongs in a text file rather than in a
  // constant nobody can reach. Steepening it trades height for airspeed: the
  // vehicle flies the same path faster, arrives with more dynamic pressure and
  // more lift in hand, and has a longer flare arc to arrest a larger sink rate
  // on. Shallowing it does the reverse. What it cannot do is change the fact
  // that this vehicle flies the approach at whatever speed the chosen slope
  // produces, because nothing regulates airspeed on the approach.
  //
  // Measured on the flight of 2026-08-25 at the default half: the slope came
  // out at 13.19 degrees and the DeltaGlider settled at 164 m/s against the
  // 180 the profile is sized around.
  double outerSlopeFraction = 0.5;  // key: outer_slope_fraction

  // The steep slope stated outright, in degrees, overriding the fraction above
  // when it is set.
  //
  // The fraction can only reach slopes the vehicle can hold in equilibrium,
  // between the clean glide and the fully braked one. That is a real ceiling
  // and it is lower than the approach this runway is built for: the Orbiter
  // User Manual, section 12.8, records the PAPI at the Shuttle Landing Facility
  // as set for twenty degrees, where the DeltaGlider's fully braked equilibrium
  // is seventeen point four. Above the braked equilibrium the vehicle gains
  // speed on the way down instead of holding it, which is the whole reason for
  // asking, so the ceiling is not one to respect.
  double outerGlideSlopeDeg = 0.0;  // key: outer_glide_slope_deg, 0 = use the fraction

  // The shallow slope stated outright, in degrees, overriding the derivation
  // when it is set.
  //
  // Derived from the energy balance it comes out at 6.6 degrees for this
  // glider, which is a sink of twenty metres per second at approach speed and
  // is not a landing. The same manual section that gives the steep slope gives
  // this one: the VASI at the Shuttle Landing Facility is set for 1.5 degrees
  // during the final flare up. Stating the slope turns the energy balance into
  // the LENGTH of the shallow segment instead, which is the right unknown: the
  // slope belongs to the runway and the length to the vehicle's speed margin.
  double innerGlideSlopeDeg = 0.0;  // key: inner_glide_slope_deg, 0 = derive it

  // Where the reference path reaches zero height, measured BEYOND the runway
  // threshold.
  //
  // Not at the threshold. A path that arrives at zero on the threshold has the
  // vehicle touching down on the kerb with the flare only just finished, and
  // any error at all puts it on the grass: the approach of 2026-08-25 hit the
  // ground fifteen hundred metres short of a threshold its reference was aiming
  // exactly at. Aiming past it means the vehicle crosses the threshold still
  // flying, a few metres up, and puts its wheels on concrete.
  //
  // The Orbiter User Manual, section 12.8, places the VASI at the Shuttle
  // Landing Facility 670 m behind the threshold, which is what that instrument
  // is for: it marks the touchdown zone.
  // The two aim points the approach is built on, and the height the flare
  // begins at.
  //
  // A runway lit for a steep approach has two of them. The steep slope is aimed
  // SHORT of the threshold and the shallow one PAST it, and the flare is the
  // arc that carries the vehicle from the first line to the second. Aiming the
  // steep slope at the threshold itself, as this did, leaves the flare nothing
  // to transition to and puts the vehicle on the ground at the kerb.
  // The two aim points the approach is built on, and the height the flare
  // begins at.
  //
  // A runway lit for a steep approach has two of them. The steep slope is aimed
  // SHORT of the threshold and the shallow one PAST it, and the flare is the
  // arc that carries the vehicle from the first line to the second. Aiming the
  // steep slope at the threshold itself, as this did, leaves the flare nothing
  // to transition to and puts the vehicle on the ground at the kerb.
  double steepAim = 0.0;      // key: steep_aim_point [m short of the threshold]
  double touchdownAim = 0.0;  // key: touchdown_aim_point [m past the threshold]
  double flareEntryHeight = 0.0;  // key: flare_entry_height [m]

  // How steeply the entry interface may be crossed, both bounds negative.
  //
  // The deorbit solver used to report the flight path angle and never test it,
  // so it was whatever hitting the range happened to produce. Range is bought
  // with the TIMING of the ignition; buying it with a bigger burn instead
  // steepens the interface, and a steep interface builds density faster than
  // the drag loop can answer.
  double entryFpaSteepest = 0.0;   // key: entry_fpa_steepest_deg
  double entryFpaShallowest = 0.0; // key: entry_fpa_shallowest_deg

  AeroTable aero;          // section: [aero]
  GuidanceParams guidance; // section: [guidance]

  // Appends the names of unset or unusable keys to missing. Returns true when
  // the profile is complete enough to fly.
  bool validate(std::vector<std::string> &missing) const;
};

// Parses the profile text format:
//
//   # comment
//   name = DeltaGlider
//   reference_area = 90.0
//   [aero]
//   # mach  aoa_deg  cl      cd
//   0.5     10.0     0.494   0.101
//
// The [aero] rows must form a complete rectangular grid: every Mach value that
// appears must appear at every angle of attack. A ragged table is a hard error,
// because the alternative is guessing what the missing corner should be.
//
// Returns false and fills error on any problem. Unknown keys are a hard error
// rather than a warning: a typo must not silently leave a field unset and then
// stop the autopilot from engaging with no explanation.
bool loadVehicleProfile(std::istream &in, VehicleProfile &profile, std::string &error);

}  // namespace deorb

#endif  // DEORB_CORE_VEHICLEPROFILE_H

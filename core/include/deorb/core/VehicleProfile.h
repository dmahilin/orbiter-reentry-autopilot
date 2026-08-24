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

struct VehicleProfile {
  std::string name;

  // Geometry
  double referenceArea = 0.0;  // wing reference area [m^2], key: reference_area

  // Entry attitude schedule
  double entryAoa = 0.0;         // key: entry_aoa_deg
  double entryAoaEndMach = 0.0;  // key: entry_aoa_end_mach
  double taemAoa = 0.0;          // key: taem_aoa_deg

  // Structural envelope
  double maxDynPressure = 0.0;  // key: max_dynamic_pressure [Pa]
  double maxWingLoad = 0.0;     // key: max_wing_load [N/m^2]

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

  double approachSpeed = 0.0;     // key: approach_speed
  double touchdownSpeed = 0.0;    // key: touchdown_speed
  double gearDownAltitude = 0.0;  // key: gear_down_altitude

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

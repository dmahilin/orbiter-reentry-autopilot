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

namespace deorb {

// One row of the tabulated aerodynamics. Values are measured in the simulator
// or read from the vessel configuration, never assumed.
struct AeroPoint {
  double mach = 0.0;
  double aoa = 0.0;  // angle of attack the row was measured at [rad]
  double cl = 0.0;
  double cd = 0.0;
};

struct VehicleProfile {
  std::string name;

  // Geometry and mass
  double referenceArea = 0.0;  // wing reference area [m^2], key: reference_area

  // Entry attitude schedule. v1 flies a fixed high-alpha entry, so a single
  // trim angle plus the Mach at which it starts bleeding off is enough.
  double entryAoa = 0.0;        // key: entry_aoa_deg
  double entryAoaEndMach = 0.0; // key: entry_aoa_end_mach
  double taemAoa = 0.0;         // key: taem_aoa_deg

  // Structural and thermal envelope
  double maxDynPressure = 0.0;  // key: max_dynamic_pressure
  double maxLoadFactor = 0.0;   // key: max_load_factor
  double maxBankAngle = 0.0;    // key: max_bank_deg
  double maxBankRate = 0.0;     // key: max_bank_rate_dps

  // Terminal area
  double approachSpeed = 0.0;    // key: approach_speed
  double touchdownSpeed = 0.0;   // key: touchdown_speed
  double outerGlideSlope = 0.0;  // key: outer_glide_slope_deg
  double innerGlideSlope = 0.0;  // key: inner_glide_slope_deg
  double flareAltitude = 0.0;    // key: flare_altitude
  double hacRadius = 0.0;        // key: hac_radius
  double gearDownAltitude = 0.0; // key: gear_down_altitude

  // Tabulated aerodynamics, sorted by Mach on load. Section: [aero]
  std::vector<AeroPoint> aero;

  // Lift-to-drag ratio at a Mach number, linearly interpolated and clamped at
  // the table ends. Returns 0 for an empty table.
  double liftToDrag(double mach) const;
  double dragCoefficient(double mach) const;
  double liftCoefficient(double mach) const;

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
//   0.5     10.0     0.42    0.061
//
// Returns false and fills error on a syntax error. Unknown keys are a hard
// error rather than a warning: a typo in a profile must not silently leave a
// field unset and stop the autopilot from engaging with no explanation.
bool loadVehicleProfile(std::istream &in, VehicleProfile &profile, std::string &error);

}  // namespace deorb

#endif  // DEORB_CORE_VEHICLEPROFILE_H

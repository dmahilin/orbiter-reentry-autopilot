#include <sstream>
#include <string>
#include <vector>

#include "TestFramework.h"
#include "deorb/core/VehicleProfile.h"

using namespace deorb;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

// A made-up vehicle used only to exercise the parser and the interpolation. It
// is not DeltaGlider and must never be copied into a shipped profile: real
// aerodynamic data comes from the vessel, never from a test fixture.
//
// The aero grid is 2 Mach by 2 angles of attack, chosen so every bilinear
// corner is distinguishable.
const char *kSyntheticProfile = R"(
# test fixture, not a real vehicle
name = TestGlider
reference_area = 100.0
entry_aoa_deg = 40.0
entry_aoa_end_mach = 10.0
entry_aoa_hold_mach = 11.0
entry_bank_authority_deg = 30.0
taem_aoa_deg = 10.0
max_dynamic_pressure = 20000.0
hold_dyn_pressure_at_entry_aoa = 5000.0
max_wing_load = 15000.0
max_load_factor = 2.5
max_bank_deg = 70.0
max_bank_rate_dps = 5.0
rcs_roll_torque = 30000.0
roll_inertia_per_mass = 8.0
pitch_inertia_per_mass = 16.0
yaw_inertia_per_mass = 22.0
cross_section_y = 187.0
rot_drag_pitch = 0.10
rot_drag_yaw = 0.13
rot_drag_roll = 0.04
aileron_roll_torque_per_pa = 6.0
elevator_pitch_torque_per_pa = 17.1
rudder_yaw_torque_per_pa = 9.8
rcs_pitch_torque = 22500
rcs_yaw_torque = 22500
effector_handover_dynp = 5000.0
speedbrake_drag_area = 4.0
gear_drag_area = 0.8
max_landing_pitch_deg = 20.0
max_landing_bank_deg = 24.0
approach_bank_limit_deg = 40.0
approach_bank_limit_altitude = 30000.0
approach_speed = 150.0
touchdown_speed = 100.0
wheel_brake_speed = 100.0
outer_slope_fraction = 0.5
outer_glide_slope_deg = 20.0
inner_glide_slope_deg = 1.5
steep_aim_point = 2000.0
touchdown_aim_point = 670.0
flare_entry_height = 800.0
entry_fpa_steepest_deg = -2.0
entry_fpa_shallowest_deg = -0.5
gear_down_altitude = 300.0

[guidance]
preentry_drag_threshold = 0.5
profile_aggressiveness = 0.2
taem_velocity = 700.0
drag_gain = 0.01
altrate_gain = 0.0005
lateral_corridor = 50000.0
azimuth_deadband_high_deg = 15.0
azimuth_deadband_low_deg = 5.0
azimuth_deadband_high_velocity = 6000.0
azimuth_deadband_low_velocity = 1000.0
min_profile_scale = 0.5
max_profile_scale = 1.8
crossrange_margin = 0.7
profile_scale_rate = 0.01

[aero]
# mach  aoa_deg  cl     cd
1.0     10.0     0.10   1.00
3.0     10.0     0.30   3.00
1.0     20.0     0.50   5.00
3.0     20.0     0.70   7.00
)";

}  // namespace

TEST(ProfileParsesEveryKey) {
  std::istringstream in(kSyntheticProfile);
  VehicleProfile profile;
  std::string error;
  CHECK(loadVehicleProfile(in, profile, error));
  CHECK(error.empty());

  CHECK(profile.name == "TestGlider");
  CHECK_NEAR(profile.referenceArea, 100.0, 1e-12);
  CHECK_NEAR(profile.maxWingLoad, 15000.0, 1e-12);
  CHECK_NEAR(profile.speedbrakeDragArea, 4.0, 1e-12);

  // Angles are stored in radians regardless of the degree suffix in the file.
  CHECK_NEAR(profile.entryAoa, 40.0 * kDeg, 1e-12);
  CHECK_NEAR(profile.maxBankAngle, 70.0 * kDeg, 1e-12);

  CHECK(profile.aero.machAxis().size() == 2);
  CHECK(profile.aero.aoaAxis().size() == 2);

  std::vector<std::string> missing;
  CHECK(profile.validate(missing));
  CHECK(missing.empty());
}

TEST(RollAuthorityScalesWithMassAndDynamicPressure) {
  std::istringstream in(kSyntheticProfile);
  VehicleProfile profile;
  std::string error;
  CHECK(loadVehicleProfile(in, profile, error));

  // 30000 N m against 10000 kg * 8 m^2 of roll inertia.
  CHECK_NEAR(profile.rcsRollAccel(10000.0), 30000.0 / 80000.0, 1e-12);
  // Aileron torque is proportional to dynamic pressure.
  CHECK_NEAR(profile.aileronRollAccel(10000.0, 1000.0), 6000.0 / 80000.0, 1e-12);
  // At the handover pressure the two effectors must be comparable, which is
  // what makes the threshold meaningful rather than decorative.
  const double rcs = profile.rcsRollAccel(10000.0);
  const double aileron = profile.aileronRollAccel(10000.0, profile.effectorHandoverDynP);
  CHECK(aileron > 0.9 * rcs);
  CHECK(aileron < 1.1 * rcs);

  // Degenerate inputs must not produce infinities in the effector mapping.
  CHECK_NEAR(profile.rcsRollAccel(0.0), 0.0, 0.0);
  CHECK_NEAR(profile.aileronRollAccel(10000.0, 0.0), 0.0, 0.0);
}

TEST(AeroTableReturnsGridCornersExactly) {
  std::istringstream in(kSyntheticProfile);
  VehicleProfile profile;
  std::string error;
  CHECK(loadVehicleProfile(in, profile, error));

  CHECK_NEAR(profile.aero.lift(1.0, 10.0 * kDeg), 0.10, 1e-12);
  CHECK_NEAR(profile.aero.lift(3.0, 10.0 * kDeg), 0.30, 1e-12);
  CHECK_NEAR(profile.aero.lift(1.0, 20.0 * kDeg), 0.50, 1e-12);
  CHECK_NEAR(profile.aero.lift(3.0, 20.0 * kDeg), 0.70, 1e-12);
  CHECK_NEAR(profile.aero.drag(3.0, 20.0 * kDeg), 7.00, 1e-12);
}

TEST(AeroTableInterpolatesBilinearly) {
  std::istringstream in(kSyntheticProfile);
  VehicleProfile profile;
  std::string error;
  CHECK(loadVehicleProfile(in, profile, error));

  // Halfway in Mach only.
  CHECK_NEAR(profile.aero.lift(2.0, 10.0 * kDeg), 0.20, 1e-12);
  // Halfway in angle of attack only.
  CHECK_NEAR(profile.aero.lift(1.0, 15.0 * kDeg), 0.30, 1e-12);
  // Centre of the cell.
  CHECK_NEAR(profile.aero.lift(2.0, 15.0 * kDeg), 0.40, 1e-12);
  CHECK_NEAR(profile.aero.drag(2.0, 15.0 * kDeg), 4.00, 1e-12);
  CHECK_NEAR(profile.aero.liftToDrag(2.0, 15.0 * kDeg), 0.10, 1e-12);
}

TEST(AeroTableClampsOutsideTheMeasuredGrid) {
  std::istringstream in(kSyntheticProfile);
  VehicleProfile profile;
  std::string error;
  CHECK(loadVehicleProfile(in, profile, error));

  // Extrapolating aerodynamic coefficients would invent data, so the edges hold
  // in both axes and in the corners.
  CHECK_NEAR(profile.aero.lift(0.1, 10.0 * kDeg), 0.10, 1e-12);
  CHECK_NEAR(profile.aero.lift(25.0, 20.0 * kDeg), 0.70, 1e-12);
  CHECK_NEAR(profile.aero.lift(2.0, -30.0 * kDeg), 0.20, 1e-12);
  CHECK_NEAR(profile.aero.lift(2.0, 80.0 * kDeg), 0.60, 1e-12);
  CHECK_NEAR(profile.aero.lift(0.1, 80.0 * kDeg), 0.50, 1e-12);
  CHECK_NEAR(profile.aero.lift(25.0, -30.0 * kDeg), 0.30, 1e-12);
}

TEST(RaggedAeroGridIsRejected) {
  std::istringstream in(
      "[aero]\n"
      "1.0  10.0  0.1  1.0\n"
      "3.0  10.0  0.3  3.0\n"
      "1.0  20.0  0.5  5.0\n");  // missing mach 3 at aoa 20
  VehicleProfile profile;
  std::string error;
  CHECK(!loadVehicleProfile(in, profile, error));
  CHECK(error.find("incomplete") != std::string::npos);
}

TEST(DuplicateAeroRowIsRejected) {
  std::istringstream in(
      "[aero]\n"
      "1.0  10.0  0.1  1.0\n"
      "1.0  10.0  0.2  2.0\n");
  VehicleProfile profile;
  std::string error;
  CHECK(!loadVehicleProfile(in, profile, error));
  CHECK(error.find("duplicate") != std::string::npos);
}

TEST(ProfileRejectsUnknownKeys) {
  std::istringstream in("name = X\nlift_over_drag = 3.0\n");
  VehicleProfile profile;
  std::string error;
  CHECK(!loadVehicleProfile(in, profile, error));
  CHECK(error.find("lift_over_drag") != std::string::npos);
}

TEST(ProfileRejectsNonNumericValues) {
  std::istringstream in("reference_area = wide\n");
  VehicleProfile profile;
  std::string error;
  CHECK(!loadVehicleProfile(in, profile, error));
  CHECK(error.find("not a number") != std::string::npos);
}

TEST(EmptyProfileNamesEveryMissingKey) {
  std::istringstream in("");
  VehicleProfile profile;
  std::string error;
  CHECK(loadVehicleProfile(in, profile, error));

  std::vector<std::string> missing;
  CHECK(!profile.validate(missing));
  CHECK(missing.size() >= 29);
  CHECK(missing.front() == "name");
}

TEST(PartialProfileDoesNotSilentlyDefault) {
  std::istringstream in("name = Half\nreference_area = 90.0\n");
  VehicleProfile profile;
  std::string error;
  CHECK(loadVehicleProfile(in, profile, error));

  std::vector<std::string> missing;
  CHECK(!profile.validate(missing));

  for (const std::string &key : missing) {
    CHECK(key != "name");
    CHECK(key != "reference_area");
  }
}

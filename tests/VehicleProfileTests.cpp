#include <sstream>
#include <string>
#include <vector>

#include "TestFramework.h"
#include "deorb/core/VehicleProfile.h"

using namespace deorb;

namespace {

// A made-up vehicle used only to exercise the parser. It is not DeltaGlider and
// must never be copied into a shipped profile: real aerodynamic data is
// measured in the simulator, never written by hand.
const char *kSyntheticProfile = R"(
# test fixture, not a real vehicle
name = TestGlider
reference_area = 100.0
entry_aoa_deg = 40.0
entry_aoa_end_mach = 10.0
taem_aoa_deg = 10.0
max_dynamic_pressure = 20000.0
max_load_factor = 2.5
max_bank_deg = 70.0
max_bank_rate_dps = 5.0
approach_speed = 150.0
touchdown_speed = 100.0
outer_glide_slope_deg = 20.0
inner_glide_slope_deg = 3.0
flare_altitude = 500.0
hac_radius = 6000.0
gear_down_altitude = 300.0

[aero]
# mach  aoa_deg  cl     cd
1.0     40.0     0.60   0.60
3.0     40.0     0.40   0.80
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
  CHECK_NEAR(profile.maxLoadFactor, 2.5, 1e-12);
  CHECK_NEAR(profile.hacRadius, 6000.0, 1e-12);

  // Angles are stored in radians regardless of the file unit suffix.
  CHECK_NEAR(profile.entryAoa, 40.0 * 3.14159265358979323846 / 180.0, 1e-12);
  CHECK_NEAR(profile.maxBankAngle, 70.0 * 3.14159265358979323846 / 180.0, 1e-12);

  CHECK(profile.aero.size() == 2);

  std::vector<std::string> missing;
  CHECK(profile.validate(missing));
  CHECK(missing.empty());
}

TEST(ProfileInterpolatesAndClampsAero) {
  std::istringstream in(kSyntheticProfile);
  VehicleProfile profile;
  std::string error;
  CHECK(loadVehicleProfile(in, profile, error));

  CHECK_NEAR(profile.liftCoefficient(2.0), 0.50, 1e-12);
  CHECK_NEAR(profile.dragCoefficient(2.0), 0.70, 1e-12);
  CHECK_NEAR(profile.liftToDrag(1.0), 1.0, 1e-12);
  CHECK_NEAR(profile.liftToDrag(3.0), 0.5, 1e-12);

  // Outside the measured range the table ends hold. Extrapolating would invent
  // aerodynamic data.
  CHECK_NEAR(profile.liftCoefficient(0.1), 0.60, 1e-12);
  CHECK_NEAR(profile.liftCoefficient(25.0), 0.40, 1e-12);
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
  CHECK(missing.size() >= 15);
  CHECK(missing.front() == "name");
}

TEST(PartialProfileDoesNotSilentlyDefault) {
  std::istringstream in("name = Half\nreference_area = 90.0\n");
  VehicleProfile profile;
  std::string error;
  CHECK(loadVehicleProfile(in, profile, error));

  std::vector<std::string> missing;
  CHECK(!profile.validate(missing));

  // The keys that were supplied must not appear in the missing list.
  for (const std::string &key : missing) {
    CHECK(key != "name");
    CHECK(key != "reference_area");
  }
}

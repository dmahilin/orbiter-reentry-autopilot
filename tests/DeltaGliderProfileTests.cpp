// Checks the shipped DeltaGlider profile, not just the parser.
//
// The profile is generated from Orbiter's own vessel source by
// tools/gen_deltaglider_profile.py. These tests exist so that regenerating it,
// or hand-editing it, cannot quietly produce a file that parses but describes a
// different vehicle.

#include <fstream>
#include <string>
#include <vector>

#include "TestFramework.h"
#include "deorb/core/VehicleProfile.h"

using namespace deorb;

namespace {

constexpr double kDeg = 3.14159265358979323846 / 180.0;

bool loadShippedProfile(VehicleProfile &profile, std::string &error) {
  std::ifstream in(DEORB_DELTAGLIDER_PROFILE);
  if (!in) {
    error = "cannot open " DEORB_DELTAGLIDER_PROFILE;
    return false;
  }
  return loadVehicleProfile(in, profile, error);
}

}  // namespace

TEST(ShippedDeltaGliderProfileLoadsAndValidates) {
  VehicleProfile profile;
  std::string error;
  CHECK(loadShippedProfile(profile, error));
  CHECK(error.empty());

  std::vector<std::string> missing;
  if (!profile.validate(missing)) {
    ::deorb_test::fail(__FILE__, __LINE__, "missing key: " + missing.front());
  }
  CHECK(profile.name == "DeltaGlider");
}

TEST(DeltaGliderGeometryMatchesTheVessel) {
  VehicleProfile profile;
  std::string error;
  CHECK(loadShippedProfile(profile, error));

  // DeltaGlider.cpp:1052, CreateAirfoil3 wing area and DeltaGlider.h damage
  // limits. If the vessel changes in a future Orbiter these must be regenerated.
  CHECK_NEAR(profile.referenceArea, 90.0, 1e-9);
  CHECK_NEAR(profile.maxDynPressure, 300e3, 1.0);
  CHECK_NEAR(profile.maxWingLoad, 16e3, 1.0);
  CHECK_NEAR(profile.speedbrakeDragArea, 4.0, 1e-9);
  CHECK_NEAR(profile.gearDragArea, 0.8, 1e-9);
}

TEST(DeltaGliderLiftCurvePeaksWhereTheVesselSaysItDoes) {
  VehicleProfile profile;
  std::string error;
  CHECK(loadShippedProfile(profile, error));

  // VLiftCoeff tabulates CL = 1.0 at 20 deg, 0.7 at 15 deg and 0.8 at 25 deg.
  CHECK_NEAR(profile.aero.lift(0.5, 20.0 * kDeg), 1.0, 1e-4);
  CHECK_NEAR(profile.aero.lift(0.5, 15.0 * kDeg), 0.7, 1e-4);
  CHECK_NEAR(profile.aero.lift(0.5, 25.0 * kDeg), 0.8, 1e-4);

  // Lift does not depend on Mach in this vessel, only drag does.
  CHECK_NEAR(profile.aero.lift(20.0, 20.0 * kDeg), profile.aero.lift(0.5, 20.0 * kDeg), 1e-9);
}

TEST(DeltaGliderHypersonicLiftToDragSupportsRangeControl) {
  VehicleProfile profile;
  std::string error;
  CHECK(loadShippedProfile(profile, error));

  // At the candidate entry attitude the vehicle must still have enough lift to
  // steer with, otherwise drag-profile guidance has no control authority and
  // the whole approach is wrong for this vessel.
  const double ld = profile.aero.liftToDrag(20.0, profile.entryAoa);
  CHECK(ld > 1.5);
  CHECK(ld < 2.5);

  // Drag must rise steeply with angle of attack, which is what makes the entry
  // attitude an energy control in the first place. The sin-squared profile drag
  // term dominates: at Mach 20 the ratio between 40 and 10 degrees is 2.36.
  CHECK(profile.aero.drag(20.0, 40.0 * kDeg) > 2.0 * profile.aero.drag(20.0, 10.0 * kDeg));
}

TEST(DeltaGliderWaveDragPeaksTransonic) {
  VehicleProfile profile;
  std::string error;
  CHECK(loadShippedProfile(profile, error));

  // oapiGetWaveDrag rises from Mach 0.75, holds between 1.0 and 1.1, then
  // decays. Sampled at a fixed angle of attack the shape must survive the grid.
  const double subsonic = profile.aero.drag(0.5, 10.0 * kDeg);
  const double transonic = profile.aero.drag(1.05, 10.0 * kDeg);
  const double hypersonic = profile.aero.drag(20.0, 10.0 * kDeg);
  CHECK(transonic > subsonic);
  CHECK(transonic > hypersonic);
  CHECK_NEAR(transonic - subsonic, 0.04 * (1.0 + 15.0 / 90.0), 1e-4);
}

TEST(DeltaGliderApproachSpeedClearsStall) {
  VehicleProfile profile;
  std::string error;
  CHECK(loadShippedProfile(profile, error));

  // Whatever margin the generator used, the approach speed has to sit above the
  // touchdown speed and both above the CLmax stall speed at the reference mass.
  const double stall = 48.1;  // derived in the profile header
  CHECK(profile.approachSpeed > profile.touchdownSpeed);
  CHECK(profile.touchdownSpeed > stall);
}

TEST(DeltaGliderRollAuthorityCoversTheEntryEnvelope) {
  VehicleProfile profile;
  std::string error;
  CHECK(loadShippedProfile(profile, error));

  // Measured entry mass in the check runs. The bank rate the guidance is
  // allowed to command has to be reachable in a fraction of a second, or the
  // lateral loop is writing cheques the vehicle cannot cash.
  const double mass = 15470.0;
  const double rcs = profile.rcsRollAccel(mass);
  CHECK(rcs > 0.2);  // rad/s^2

  const double timeToRate = profile.maxBankRate / rcs;
  CHECK(timeToRate < 1.0);  // seconds, on RCS alone with no aerodynamic help

  // The handover pressure must be where the two effectors actually cross over.
  const double aileron = profile.aileronRollAccel(mass, profile.effectorHandoverDynP);
  CHECK(aileron > 0.9 * rcs);
  CHECK(aileron < 1.1 * rcs);
}

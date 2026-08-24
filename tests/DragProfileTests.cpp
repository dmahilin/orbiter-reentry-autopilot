// The reference drag profile is what the entry guidance tracks and what the
// deorbit burn aims into, so its shape, its scaling law and its footprint all
// need to hold before anything is built on top of them.

#include <cmath>
#include <fstream>
#include <string>

#include "TestFramework.h"
#include "deorb/core/guidance/DragProfile.h"

using namespace deorb;
using namespace deorb::guidance;

namespace {

constexpr double kRadius = 6371000.0;

PlanetModel earth() {
  PlanetModel p;
  p.meanRadius = kRadius;
  p.mu = 3.986004418e14;
  p.rotationRate = 7.292115e-5;
  p.surfaceDensity = 1.225;
  p.scaleHeight = 8500.0;
  p.speedOfSoundSL = 340.0;
  return p;
}

bool loadShipped(VehicleProfile &profile, std::string &error) {
  std::ifstream in(DEORB_DELTAGLIDER_PROFILE);
  if (!in) {
    error = "cannot open " DEORB_DELTAGLIDER_PROFILE;
    return false;
  }
  return loadVehicleProfile(in, profile, error);
}

DragProfile shippedProfile(VehicleProfile &vehicle) {
  std::string error;
  loadShipped(vehicle, error);
  DragProfile dp;
  dp.configure(vehicle.guidance, earth(), vehicle);
  return dp;
}

}  // namespace

TEST(ReferenceDragIsPositiveAndContinuousAcrossPhases) {
  VehicleProfile vehicle;
  DragProfile dp = shippedProfile(vehicle);
  const double r = kRadius + 60000.0;

  double previous = dp.drag(7800.0, r);
  CHECK(previous > 0.0);
  // Step down through every phase boundary and require no jump larger than a
  // few per cent. A discontinuity here shows up in flight as a bank slam.
  for (double v = 7800.0; v > 700.0; v -= 25.0) {
    const double d = dp.drag(v, r);
    CHECK(d > 0.0);
    CHECK(std::fabs(d - previous) < 0.1 * std::max(previous, 1.0));
    previous = d;
  }
}

TEST(ReferenceDragFollowsTheDesignedTemperatureControlShape) {
  VehicleProfile vehicle;
  DragProfile dp = shippedProfile(vehicle);
  const double r = kRadius + 60000.0;

  // The generator fitted the first segment through these three points.
  CHECK_NEAR(dp.drag(7800.0, r), 3.0, 0.05);
  CHECK_NEAR(dp.drag(6800.0, r), 6.5, 0.05);
  CHECK_NEAR(dp.drag(6000.0, r), 9.0, 0.05);
  // And the second through these.
  CHECK_NEAR(dp.drag(5200.0, r), 12.0, 0.05);
  CHECK_NEAR(dp.drag(4500.0, r), 14.0, 0.05);
}

TEST(ScalingTheProfileScalesDragAndInvertsRange) {
  VehicleProfile vehicle;
  DragProfile dp = shippedProfile(vehicle);
  const double r = kRadius + 60000.0;

  const double dragAtOne = dp.drag(6000.0, r);
  const double rangeAtOne = dp.predictedRange(7000.0, 1000.0, r);

  dp.setScale(1.5);
  CHECK_NEAR(dp.scale(), 1.5, 1e-12);
  CHECK_NEAR(dp.drag(6000.0, r), 1.5 * dragAtOne, 1e-9);
  // More drag means less range, in exact inverse proportion, which is what
  // makes the range loop a division rather than a search.
  CHECK_NEAR(dp.predictedRange(7000.0, 1000.0, r), rangeAtOne / 1.5, 1.0);
}

TEST(ProfileScaleIsClampedToTheConfiguredLimits) {
  VehicleProfile vehicle;
  DragProfile dp = shippedProfile(vehicle);

  dp.setScale(100.0);
  CHECK_NEAR(dp.scale(), vehicle.guidance.maxProfileScale, 1e-12);
  dp.setScale(0.001);
  CHECK_NEAR(dp.scale(), vehicle.guidance.minProfileScale, 1e-12);
}

TEST(RangeControlSolvesForTheScaleInOneStep) {
  VehicleProfile vehicle;
  DragProfile dp = shippedProfile(vehicle);
  const double r = kRadius + 60000.0;
  const double speed = 7000.0;

  // Ask for a range the profile can actually deliver, then check that adopting
  // the returned scale really does predict that range.
  const double wanted = 0.8 * dp.predictedRange(speed, vehicle.guidance.taemVelocity, r);
  bool clamped = true;
  const double scale = dp.scaleForRange(wanted, speed, r, clamped);
  CHECK(!clamped);

  dp.setScale(scale);
  CHECK_NEAR(dp.predictedRange(speed, vehicle.guidance.taemVelocity, r), wanted, 100.0);
}

TEST(RangeControlReportsWhenTheDemandIsOutsideTheProfile) {
  VehicleProfile vehicle;
  DragProfile dp = shippedProfile(vehicle);
  const double r = kRadius + 60000.0;

  bool clamped = false;
  dp.scaleForRange(10.0, 7000.0, r, clamped);  // 10 m to go from orbital speed
  CHECK(clamped);
}

TEST(FootprintBracketsTheAchievableRange) {
  VehicleProfile vehicle;
  DragProfile dp = shippedProfile(vehicle);
  const double r = kRadius + 120000.0;

  const Footprint fp = dp.footprint(7800.0, r);
  CHECK(fp.minRange > 0.0);
  CHECK(fp.maxRange > fp.minRange);

  // The nominal profile must fall inside its own footprint, or range control
  // starts every entry already clamped.
  const double nominal = dp.predictedRange(7800.0, vehicle.guidance.taemVelocity, r);
  CHECK(nominal > fp.minRange);
  CHECK(nominal < fp.maxRange);

  // Crossrange has to be a usable fraction of the downrange, otherwise the
  // deorbit burn has to null the plane error entirely and the lateral loop has
  // nothing to do.
  CHECK(fp.maxCrossrange > 0.0);
  CHECK(fp.maxCrossrange < fp.maxRange);
}

TEST(ReferenceAltitudeRateIsDescending) {
  VehicleProfile vehicle;
  DragProfile dp = shippedProfile(vehicle);
  const double r = kRadius + 60000.0;

  // Along a drag profile that increases as the vehicle slows, the vehicle must
  // be descending into denser air. A positive reference altitude rate here
  // would mean the reference asks the vehicle to climb while decelerating.
  CHECK(dp.altitudeRate(7000.0, r) < 0.0);
  CHECK(dp.altitudeRate(5000.0, r) < 0.0);
}

TEST(PhaseSequenceAdvancesAsTheVehicleSlows) {
  VehicleProfile vehicle;
  DragProfile dp = shippedProfile(vehicle);

  CHECK(dp.phaseForVelocity(7000.0) == Phase::TemperatureControl);
  CHECK(dp.phaseForVelocity(3000.0) == Phase::EquilibriumGlide);
  CHECK(dp.phaseForVelocity(1000.0) == Phase::Transition);
  CHECK(dp.phaseForVelocity(500.0) == Phase::Taem);
}

TEST(VehicleCanActuallyHoldTheReferenceAtEntry) {
  VehicleProfile vehicle;
  DragProfile dp = shippedProfile(vehicle);

  // The reference is only a plan if the vehicle can fly it. At entry the
  // vertical lift has to make up gravity less the centrifugal term, so the
  // reference implies a required vertical lift-to-drag ratio. The vehicle must
  // be able to sit on both sides of it: with wings level it must have more
  // vertical lift than required, and at the bank limit it must have less.
  //
  // Failing the second half is what an entry attitude with too much lift looks
  // like. It does not show up as an error anywhere: the vehicle simply cannot
  // come down, balloons above the profile, and the range control saturates.
  const double speed = 7300.0;
  const double radius = kRadius + 70000.0;
  const PlanetModel planet = earth();

  const double g = planet.mu / (radius * radius);
  const double required = (g - speed * speed / radius) / dp.drag(speed, radius);
  CHECK(required > 0.0);

  const double mach = speed / planet.speedOfSoundSL;
  const double available = vehicle.aero.liftToDrag(mach, vehicle.entryAoa);
  const double atBankLimit = available * std::cos(vehicle.maxBankAngle);

  CHECK(available > required);     // wings level: can hold or climb
  CHECK(atBankLimit < required);   // at the bank limit: can descend

  // And there has to be usable margin on the descending side, or the entry
  // spends the whole time saturated against the bank limit.
  CHECK(atBankLimit < 0.8 * required);
}

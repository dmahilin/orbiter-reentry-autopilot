// The reference drag profile is what the entry guidance tracks and what the
// deorbit burn aims into, so its shape, its scaling law and its footprint all
// need to hold before anything is built on top of them.

#include <cmath>
#include <fstream>
#include <string>
#include <vector>

#include "TestFramework.h"
#include "deorb/core/guidance/DragProfile.h"

using namespace deorb;
using namespace deorb::guidance;

namespace {

// The terminal interface as a speed, converted the way the code under test
// converts it: the interface is a Mach number and sea level sound speed is the
// fixed reference both the profile and the planner use.
double taemSpeed(const VehicleProfile &v) { return v.guidance.taemMach * 340.0; }

constexpr double kRadius = 6371000.0;
constexpr double kDeg = 3.14159265358979323846 / 180.0;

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

TEST(ReferenceSitsBetweenTheLimitsTheVehicleSets) {
  VehicleProfile vehicle;
  DragProfile dp = shippedProfile(vehicle);
  const double r = kRadius + 60000.0;
  dp.setFlightCondition(15470.0, vehicle.entryAoa, 20.0, 20.0 * 340.0);

  // The shape is no longer a curve fitted through chosen points: it is the
  // equilibrium glide drag underneath, the load factor ceiling above, and one
  // parameter saying where between them to sit. So the only thing to assert is
  // that it really does sit between them.
  for (double v = 7300.0; v > 1500.0; v -= 200.0) {
    const double d = dp.drag(v, r);
    const double ceiling = dp.dragCeiling(v);
    CHECK(d > 0.0);
    CHECK(d <= ceiling * 1.0001);
  }
}

TEST(ReferenceDragRisesAsTheVehicleSlows) {
  VehicleProfile vehicle;
  DragProfile dp = shippedProfile(vehicle);
  const double r = kRadius + 60000.0;
  dp.setFlightCondition(15470.0, vehicle.entryAoa, 20.0, 20.0 * 340.0);

  // The equilibrium drag rises as the centrifugal relief disappears, and the
  // reference follows it. That rise is the shape of an entry profile, and it
  // comes from the vehicle rather than from anything written down.
  CHECK(dp.drag(5000.0, r) > dp.drag(7300.0, r));
  CHECK(dp.drag(3000.0, r) > dp.drag(5000.0, r));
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
  const double wanted = 0.8 * dp.predictedRange(speed, taemSpeed(vehicle), r);
  const RangeSolution solution = dp.solveForRange(wanted, speed, r);
  CHECK_NEAR(solution.margin, 0.0, 1e-9);

  dp.setScale(solution.scale);
  CHECK_NEAR(dp.predictedRange(speed, taemSpeed(vehicle), r), wanted, 100.0);
}

TEST(RangeControlReportsWhenTheDemandIsOutsideTheProfile) {
  VehicleProfile vehicle;
  DragProfile dp = shippedProfile(vehicle);
  const double r = kRadius + 60000.0;

  // Ten metres to go from orbital speed: no allowed scale can lose that much
  // energy in that distance, and the margin has to say so and say by how much.
  const RangeSolution high = dp.solveForRange(10.0, 7000.0, r);
  CHECK(high.margin < 0.0);
  CHECK(high.requiredScale > vehicle.guidance.maxProfileScale);
  CHECK_NEAR(high.margin, 10.0 - high.minRange, 1.0);

  // Half the planet to go: no allowed scale stretches that far.
  const RangeSolution low = dp.solveForRange(20000000.0, 7000.0, r);
  CHECK(low.margin > 0.0);
  CHECK(low.requiredScale < vehicle.guidance.minProfileScale);

  // The case that was silent. A demand of zero or less is the extreme long
  // case, not a missing input, and returning there reporting nothing is what
  // let the range loop go quiet for the last stretch of a long miss.
  const RangeSolution overhead = dp.solveForRange(-50000.0, 7000.0, r);
  CHECK(overhead.margin < 0.0);
  CHECK_NEAR(overhead.scale, vehicle.guidance.maxProfileScale, 1e-12);

  // Inside the footprint the margin is exactly zero, so the guidance has a
  // continuous quantity to act on rather than a switch to debounce.
  const double flyable = dp.predictedRange(7000.0, taemSpeed(vehicle), r);
  CHECK_NEAR(dp.solveForRange(flyable, 7000.0, r).margin, 0.0, 1e-9);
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
  const double nominal = dp.predictedRange(7800.0, taemSpeed(vehicle), r);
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
  dp.setFlightCondition(15470.0, vehicle.entryAoa, 20.0, 20.0 * 340.0);

  // The phases name which constraint is doing the work: the ceiling early, the
  // equilibrium drag late.
  CHECK(dp.phaseForVelocity(7000.0) == Phase::TemperatureControl);

  // Below the interface speed the entry is in its LAST phase and NOT in the
  // terminal one. Whether the terminal phase has begun is the autopilot's
  // decision, taken by asking handover() and now gated on the capture zone; a
  // reference profile that answered Taem here took that decision away from it
  // and bypassed the gate entirely. See DragProfile::phaseForVelocity.
  // 300 m/s is below the Mach 1 interface; 500 used to be below the old one
  // and is now honestly ranked, so it only has to be SOME entry phase.
  CHECK(dp.phaseForVelocity(300.0) == Phase::Transition);
  CHECK(isEntryPhase(dp.phaseForVelocity(500.0)));

  // Every phase the sweep names must be one of the entry phases. Monotonicity
  // is NOT asserted here any more and that is deliberate.
  //
  // This function ranks by how much of the drag ceiling the equilibrium glide is
  // using, and the ceiling now carries a dynamic pressure limit as well as a
  // load factor one. Those two bind at different speeds, so the ratio genuinely
  // is not monotone, and asserting that it were meant either weakening the
  // ceiling or pretending. The sequencing belongs to the guidance, which holds
  // the furthest phase reached; see DragProfileGuidance::update.
  for (double v = 7300.0; v > taemSpeed(vehicle); v -= 50.0) {
    const Phase p = dp.phaseForVelocity(v);
    CHECK(isEntryPhase(p));
  }
}

TEST(VehicleCanActuallyHoldTheReferenceAtEntry) {
  VehicleProfile vehicle;
  DragProfile dp = shippedProfile(vehicle);
  const PlanetModel planet = earth();
  const double radius = kRadius + 70000.0;

  // At the mass the profile itself says is the most that may be flown, not at a
  // number typed here.
  //
  // This used to fly 15470 kg, which was the mass of one recorded flight. Once
  // the holding pressure became a measured CURVE rather than a single number at
  // the entry attitude, the limit fell to about 13.1 t - the curve has a
  // minimum near twenty degrees, and the schedule passes through it - and the
  // reference stopped being flyable at 15470 kg in the last few hundred metres
  // per second of this sweep. That is not a broken reference. It is the mass
  // limit doing its job, and a test that asserts flyability has to ask the
  // question at a mass the vehicle is allowed to have.
  const double mass = dp.maxEntryMass(kRadius);
  CHECK(mass > 0.0);
  dp.setFlightCondition(mass, vehicle.entryAoa, 20.0, 20.0 * 340.0);

  // The reference is only a plan if the vehicle can fly it. Holding it needs a
  // vertical lift-to-drag ratio of (g - V^2/r) / D_ref, and the vehicle must be
  // able to bracket that: at least that much with wings level, and less than it
  // at the bank limit, or it cannot come down.
  //
  // Deriving the reference from the equilibrium drag makes the first half true
  // by construction, which is the point of deriving it. The test still asserts
  // it, because a future change to the shape could break what is currently a
  // structural guarantee.
  for (double speed = 7300.0; speed > 2000.0; speed -= 250.0) {
    const double g = planet.mu / (radius * radius);
    const double net = g - speed * speed / radius;
    if (net <= 0.0) continue;

    // At the attitude the vehicle will be holding at this speed, not at the one
    // it starts the entry with. The reference is built against the scheduled
    // attitude, so asking whether it is flyable at a different one compares two
    // different vehicles.
    const double required = net / dp.drag(speed, radius);
    const double available = vehicle.aero.liftToDrag(dp.machAt(speed), dp.aoaAt(speed));

    CHECK(available >= required * 0.999);
    CHECK(available * std::cos(vehicle.maxBankAngle) < required);
  }
}

// The entry mass limit.
//
// This is the one entry limit that scales one for one with everything else, and
// the flight of 2026-08-25 was lost to it: 21 tonnes flown against a limit near
// 17, the nose lost at Mach 11, and 49 km of surplus energy height arriving at
// the terminal interface with nothing able to absorb it.
TEST(MaximumEntryMassSitsExactlyOnTheHoldingPressure) {
  VehicleProfile vehicle;
  DragProfile dp = shippedProfile(vehicle);

  const double limit = dp.maxEntryMass(kRadius);
  CHECK(limit > 0.0);

  // At that mass the equilibrium glide must touch the holding pressure at its
  // worst point and stay under it everywhere else. Walked here from the lift
  // curve directly rather than trusting the loop that produced the number.
  const PlanetModel planet = earth();
  const double sound = planet.speedOfSoundSL;
  const double taemMach = taemSpeed(vehicle) / sound;
  double worst = 0.0;
  for (double v = taemSpeed(vehicle); v < 7800.0; v += 25.0) {
    const double net = planet.mu / (kRadius * kRadius) - v * v / kRadius;
    if (net <= 0.0) continue;
    const double aoa = scheduledAoa(vehicle, taemMach, v / sound);
    const double cl = vehicle.aero.lift(v / sound, aoa);
    if (cl <= 1e-6) continue;
    const double needed = limit * net / (vehicle.referenceArea * cl);
    const double allowed = dp.dynPressureLimitAt(aoa);
    if (allowed > 0.0) worst = std::max(worst, needed / allowed);
  }
  CHECK(worst < 1.001);
  CHECK(worst > 0.99);
}

// Mass and the holding pressure are the same lever seen from two ends: the
// glide needs q proportional to m, so doubling what the effectors can hold
// doubles what may be flown. This is why the fifty degree entry attitude fails
// twice over - it halves the lift coefficient AND needs more pressure to hold.
TEST(EntryMassScalesWithTheHoldingPressure) {
  VehicleProfile vehicle;
  std::string error;
  loadShipped(vehicle, error);
  CHECK(error.empty());

  DragProfile base;
  base.configure(vehicle.guidance, earth(), vehicle);

  // The knob is the measured curve now, so the curve is what gets doubled. The
  // scalar below it is kept in step so the profile stays self-consistent, but
  // it is no longer what DragProfile reads.
  VehicleProfile stronger = vehicle;
  stronger.holdDynPressure = vehicle.holdDynPressure * 2.0;
  if (!vehicle.pitchAuthority.empty()) {
    std::vector<double> q = vehicle.pitchAuthority.limits();
    for (double &v : q) v *= 2.0;
    std::string tableError;
    CHECK(stronger.pitchAuthority.set(vehicle.pitchAuthority.aoaAxis(), q, tableError));
    CHECK(tableError.empty());
  }
  DragProfile twice;
  twice.configure(vehicle.guidance, earth(), stronger);

  CHECK_NEAR(twice.maxEntryMass(kRadius), 2.0 * base.maxEntryMass(kRadius),
             0.02 * base.maxEntryMass(kRadius));
}

// Reaching an attitude is a different question from holding it.
//
// The measured holding curve has a minimum near twenty degrees, so the band
// between about fifteen and thirty degrees can be impassable at a dynamic
// pressure at which BOTH ends are perfectly holdable. A guidance law that only
// asks "can this attitude be held" will command the far side and get the near
// side, which is what happened in Orbiter on the 400 km deorbit of 2026-08-27:
// forty degrees commanded at 3000 Pa, eighteen delivered.
TEST(TheReachableAttitudeStopsAtTheTrough) {
  VehicleProfile vehicle;
  DragProfile dp = shippedProfile(vehicle);

  const double trough = dp.dynPressureLimitAt(22.5 * kDeg);
  const double atEntry = dp.dynPressureLimitAt(40.0 * kDeg);
  CHECK(trough < atEntry);

  // Below everything, the whole range is available.
  CHECK_NEAR(dp.reachableAoa(14.0 * kDeg, 40.0 * kDeg, 0.5 * trough), 40.0 * kDeg, 1e-9);

  // Between the two limits the far side is holdable and still unreachable from
  // below, and what comes back is short of the trough rather than past it.
  const double between = 0.5 * (trough + atEntry);
  const double reached = dp.reachableAoa(14.0 * kDeg, 40.0 * kDeg, between);
  CHECK(reached < 25.0 * kDeg);
  CHECK(reached > 14.0 * kDeg);

  // A vehicle already above the trough is not dragged back down through it.
  CHECK_NEAR(dp.reachableAoa(40.0 * kDeg, 40.0 * kDeg, between), 40.0 * kDeg, 1e-9);

  // Lowering the nose never needs a search: the air is doing it.
  CHECK_NEAR(dp.reachableAoa(40.0 * kDeg, 10.0 * kDeg, 50000.0), 10.0 * kDeg, 1e-9);
}

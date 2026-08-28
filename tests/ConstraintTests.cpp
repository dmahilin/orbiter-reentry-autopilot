// The corridor, as signed margins.
//
// The point of these is not that the arithmetic is hard. It is that a limit
// which is stated in a profile and used by nothing is indistinguishable from a
// limit that does not exist, and max_wing_load was in exactly that condition:
// required by the loader, asserted by two profile tests, and read by no
// computation anywhere in the project.

#include <cmath>
#include <string>

#include "TestFramework.h"
#include "deorb/core/plan/Constraints.h"

using namespace deorb;
using namespace deorb::plan;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

PlanetModel earth() {
  PlanetModel p;
  p.meanRadius = 6371000.0;
  p.mu = 3.986004418e14;
  p.rotationRate = 7.292115e-5;
  p.surfaceDensity = 1.225;
  p.scaleHeight = 8500.0;
  p.speedOfSoundSL = 340.0;
  return p;
}

// A vehicle with every limit stated, so a test can turn one off and see the
// difference rather than guessing which ones were in play.
VehicleProfile vehicle() {
  VehicleProfile v;
  v.referenceArea = 90.0;
  v.maxDynPressure = 300000.0;
  v.minDynPressure = 3600.0;
  v.maxWingLoad = 16000.0;
  v.minWingLoad = -10000.0;
  v.maxLoadFactor = 3.0;
  v.minLoadFactor = 0.0;
  v.holdDynPressure = 4030.0;
  v.entryAoa = 40.0 * kDeg;

  // A lift curve that crosses zero, so the negative limits have something to
  // be tested against, and a single peak so the load factor terms move.
  std::string error;
  v.aero.set({0.5, 25.0}, {-10.0 * kDeg, 0.0, 20.0 * kDeg, 40.0 * kDeg},
             {-0.4, -0.4, 0.0, 0.0, 1.0, 1.0, 0.45, 0.45},
             {0.05, 0.05, 0.02, 0.02, 0.35, 0.35, 0.9, 0.9}, error);
  return v;
}

VehicleState at(double dynPressure, double aoa, double mass = 13100.0) {
  VehicleState s;
  s.mass = mass;
  s.dynPressure = dynPressure;
  s.aoa = aoa;
  s.mach = 5.0;
  s.altitude = 30000.0;
  s.radius = 6371000.0 + 30000.0;
  s.groundSpeed = 1500.0;
  return s;
}

const Margin *find(const Corridor &c, const std::string &name) {
  for (const Margin &m : c.limits) {
    if (name == m.name) return &m;
  }
  return nullptr;
}

}  // namespace

TEST(AMarginIsSignedTheSameWayForUpperAndLowerLimits) {
  const Corridor c = check(vehicle(), earth(), at(10000.0, 5.0 * kDeg), 5.0 * kDeg);

  // Comfortably inside the dynamic pressure ceiling and above the floor. Both
  // margins positive, and a reader does not need to know which kind each is.
  const Margin *ceiling = find(c, "max dynamic pressure");
  const Margin *floor = find(c, "min dynamic pressure");
  CHECK(ceiling && floor);
  CHECK(ceiling->margin > 0.0);
  CHECK(floor->margin > 0.0);
  CHECK(std::fabs(ceiling->margin - (300000.0 - 10000.0)) < 1e-6);
  CHECK(std::fabs(floor->margin - (10000.0 - 3600.0)) < 1e-6);
  CHECK(c.satisfied());
}

TEST(BelowTheDynamicPressureFloorIsAViolationWithItsSize) {
  const Corridor c = check(vehicle(), earth(), at(3000.0, 5.0 * kDeg), 5.0 * kDeg);
  const Margin *floor = find(c, "min dynamic pressure");
  CHECK(floor && floor->violated());
  CHECK(std::fabs(floor->margin - (3000.0 - 3600.0)) < 1e-6);
  CHECK(!c.satisfied());

  // And the refusal names it rather than merely failing.
  const Margin first = c.firstViolation();
  CHECK(std::string(first.name) == "min dynamic pressure");
  CHECK(std::string(first.units) == "Pa");
}

// The high-alpha ceiling applies to an attitude being HELD, not to one the
// vehicle is passing through, so at a low angle of attack it is not stated at
// all rather than stated and satisfied. The difference matters: a planner that
// cannot tell "no limit here" from "inside the limit" will report a binding
// constraint that does not exist.
TEST(TheEntryAttitudeCeilingExistsOnlyWhileThatAttitudeIsCommanded) {
  const VehicleState s = at(5000.0, 40.0 * kDeg);

  const Corridor holding = check(vehicle(), earth(), s, 40.0 * kDeg);
  const Margin *high = find(holding, "hold at entry attitude");
  CHECK(high && high->stated);
  CHECK(high->violated());
  CHECK(std::fabs(high->margin - (4030.0 - 5000.0)) < 1e-6);

  const Corridor gliding = check(vehicle(), earth(), s, 5.0 * kDeg);
  const Margin *low = find(gliding, "hold at entry attitude");
  CHECK(low && !low->stated);
  CHECK(!low->violated());
}

// A limit the profile does not give must come back unstated, never as a limit
// of zero. min_wing_load is optional precisely so that adding it does not fail
// every profile that predates it.
TEST(AnUnstatedLimitIsNotALimitOfZero) {
  VehicleProfile v = vehicle();
  v.minWingLoad = 0.0;
  v.minLoadFactor = 0.0;

  const Corridor c = check(v, earth(), at(10000.0, -5.0 * kDeg), -5.0 * kDeg);
  const Margin *wing = find(c, "min wing load");
  const Margin *load = find(c, "min load factor");
  CHECK(wing && !wing->stated);
  CHECK(load && !load->stated);

  // Negative lift at a negative angle of attack, so both would read as
  // violations if an unstated limit were treated as zero.
  CHECK(wing->value < 0.0);
  CHECK(c.satisfied());
}

// Margins are in different units - Pa, N/m2, g - so "the tightest" cannot be
// the smallest number. It has to be the smallest FRACTION of its own limit, and
// the first version of this compared 2.36 g against 50 Pa and reported the load
// factor as binding when the vehicle was fifty pascals from stalling.
TEST(TheBindingConstraintIsTheTightestFractionOfItsOwnLimit) {
  // Fifty pascals above the floor, and far from everything else.
  const Corridor c = check(vehicle(), earth(), at(3650.0, 5.0 * kDeg), 5.0 * kDeg);
  const Margin binding = c.binding();
  CHECK(std::string(binding.name) == "min dynamic pressure");
  CHECK(std::fabs(binding.margin - 50.0) < 1e-6);
}

TEST(WingLoadAndLoadFactorAgreeByDefinition) {
  const VehicleProfile v = vehicle();
  const Corridor c = check(v, earth(), at(20000.0, 20.0 * kDeg), 20.0 * kDeg);
  const Margin *wing = find(c, "max wing load");
  const Margin *load = find(c, "max load factor");
  CHECK(wing && load);

  // n = L / W, and L = wingLoad * S. One is the other; if they ever disagree
  // the corridor is reporting two different vehicles.
  const double g0 = earth().mu / (earth().meanRadius * earth().meanRadius);
  const double expected = wing->value * v.referenceArea / (13100.0 * g0);
  CHECK(std::fabs(load->value - expected) < 1e-9);
}

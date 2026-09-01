// The energy channel of a planned route.
//
// The band and the target are the route selection's own, so the properties here
// are mostly about the two loops not pulling against each other: the planner
// puts the requirement at a place in the band and this loop corrects towards
// the same place, never towards a different one.

#include <cmath>
#include <fstream>
#include <string>

#include "TestFramework.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/core/plan/Route.h"
#include "deorb/core/terminal/RouteEnergy.h"

using namespace deorb;

namespace {

VehicleProfile deltaGlider() {
  VehicleProfile profile;
  std::ifstream in(DEORB_DELTAGLIDER_PROFILE);
  std::string error;
  const bool ok = loadVehicleProfile(in, profile, error);
  CHECK(ok);
  return profile;
}

PlanetModel earth() {
  PlanetModel p;
  p.meanRadius = 6371000.0;
  p.mu = 3.986004418e14;
  return p;
}

terminal::RouteEnergy loop() {
  terminal::RouteEnergy e;
  e.configure(deltaGlider(), earth());
  return e;
}

// A route priced below the terminal interface, where the band is an energy.
plan::Route belowInterface(double low, double high) {
  plan::Route r;
  r.valid = true;
  r.pricedAsEntry = false;
  r.dissipationLeast = low;
  r.dissipationMost = high;
  return r;
}

}  // namespace

TEST(TheBandPositionIsMeasuredNowRatherThanRememberedFromTheSelection) {
  const terminal::RouteEnergy e = loop();
  const plan::Route r = belowInterface(10000.0, 20000.0);
  const VehicleProfile profile = deltaGlider();

  const terminal::RouteEnergyState low =
      e.update(r, 11000.0, 1.0, profile.taemAoa);
  const terminal::RouteEnergyState mid =
      e.update(r, 15000.0, 1.0, profile.taemAoa);
  const terminal::RouteEnergyState high =
      e.update(r, 19000.0, 1.0, profile.taemAoa);

  CHECK(low.valid);
  CHECK_NEAR(low.bandPosition, 0.1, 1e-9);
  CHECK_NEAR(mid.bandPosition, 0.5, 1e-9);
  CHECK_NEAR(high.bandPosition, 0.9, 1e-9);
}

TEST(TheBrakeAnswersSurplusAndIsSilentOnAShortfall) {
  const terminal::RouteEnergy e = loop();
  const plan::Route r = belowInterface(10000.0, 20000.0);
  const VehicleProfile profile = deltaGlider();

  // At the selection's own target the brake has nothing to do, which is the
  // whole point of aiming below the middle: the plan is chosen so that the
  // brake starts closed.
  const terminal::RouteEnergyState onPlan =
      e.update(r, 13000.0, 1.0, profile.taemAoa);
  CHECK_NEAR(onPlan.bandPosition, 0.3, 1e-9);
  CHECK_NEAR(onPlan.error, 0.0, 1e-9);
  CHECK_NEAR(onPlan.speedbrake, 0.0, 1e-9);

  // Surplus opens it.
  const terminal::RouteEnergyState heavy =
      e.update(r, 16000.0, 1.0, profile.taemAoa);
  CHECK(heavy.error > 0.0);
  CHECK(heavy.speedbrake > 0.0);

  // A shortfall does not close anything further than shut, because a brake
  // cannot add energy and a command that pretended otherwise would hide the
  // one failure nothing recovers from.
  const terminal::RouteEnergyState lightState =
      e.update(r, 10500.0, 1.0, profile.taemAoa);
  CHECK(lightState.error < 0.0);
  CHECK_NEAR(lightState.speedbrake, 0.0, 1e-9);
}

TEST(TheBrakeSaturatesAndSaysSoRatherThanSilentlySitting) {
  const terminal::RouteEnergy e = loop();
  const plan::Route r = belowInterface(10000.0, 20000.0);
  const VehicleProfile profile = deltaGlider();

  const terminal::RouteEnergyState far =
      e.update(r, 19900.0, 1.0, profile.taemAoa);
  CHECK_NEAR(far.speedbrake, 1.0, 1e-9);
  CHECK(far.outOfBrake);

  // Just inside its range it is not yet complaining.
  const terminal::RouteEnergyState working =
      e.update(r, 15000.0, 1.0, profile.taemAoa);
  CHECK(working.speedbrake > 0.0);
  CHECK(working.speedbrake < 1.0);
  CHECK(!working.outOfBrake);
}

TEST(TheAttitudeIsUntouchableAboveTheHoldMach) {
  const terminal::RouteEnergy e = loop();
  const plan::Route r = belowInterface(10000.0, 20000.0);
  const VehicleProfile profile = deltaGlider();

  // Above the hold Mach NEITHER lever exists, and this test asserted the
  // opposite until 2026-09-01: it demanded the brake open with the attitude
  // held. That is taking with one hand what the limit protects with the other,
  // because the brake spends the same pitch authority that holds the forty
  // degrees. Flown, it opened at 93 km and Mach 27.5 and the attitude broke to
  // 46 degrees in the same samples.
  const terminal::RouteEnergyState hot =
      e.update(r, 19000.0, profile.entryAoaHoldMach + 1.0, profile.entryAoa);
  CHECK_NEAR(hot.aoa, profile.entryAoa, 1e-12);
  CHECK_NEAR(hot.speedbrake, 0.0, 1e-12);

  // Below it the attitude becomes a lever.
  const terminal::RouteEnergyState cool =
      e.update(r, 19000.0, profile.entryAoaHoldMach - 1.0, profile.taemAoa);
  CHECK(cool.aoa > profile.taemAoa);
}

TEST(TheAttitudeTrimsWithinItsTwoStatedEndsAndNeverOutside) {
  const terminal::RouteEnergy e = loop();
  const plan::Route r = belowInterface(10000.0, 20000.0);
  const VehicleProfile profile = deltaGlider();
  const double mach = 2.0;

  for (double energy = 9000.0; energy <= 21000.0; energy += 250.0) {
    const terminal::RouteEnergyState s = e.update(r, energy, mach, profile.taemAoa);
    CHECK(s.aoa >= std::min(profile.taemAoa, profile.entryAoa) - 1e-9);
    CHECK(s.aoa <= std::max(profile.taemAoa, profile.entryAoa) + 1e-9);
  }

  // More surplus asks for more attitude, because more of it is more drag.
  const terminal::RouteEnergyState little = e.update(r, 14000.0, mach, profile.taemAoa);
  const terminal::RouteEnergyState lots = e.update(r, 18000.0, mach, profile.taemAoa);
  CHECK(lots.aoa > little.aoa);
}

TEST(AboveTheInterfaceThisLoopLeavesTheEnergyToTheProfileScale) {
  const terminal::RouteEnergy e = loop();
  const VehicleProfile profile = deltaGlider();

  // Priced as an entry the band is a ground track, and the lever inside it is
  // the profile scale, which the entry guidance already owns. This loop has no
  // business correcting there and does not.
  plan::Route r;
  r.valid = true;
  r.pricedAsEntry = true;
  r.dissipationLeast = 200000.0;
  r.dissipationMost = 500000.0;
  r.entryLength = 350000.0;

  const terminal::RouteEnergyState s = e.update(r, 120000.0, 6.0, profile.entryAoa);
  CHECK(s.valid);
  CHECK_NEAR(s.error, 0.0, 1e-12);
  CHECK_NEAR(s.speedbrake, 0.0, 1e-12);
  CHECK_NEAR(s.aoa, profile.entryAoa, 1e-12);
}

TEST(AnInvalidRouteCommandsNothingAndSaysSo) {
  const terminal::RouteEnergy e = loop();
  const VehicleProfile profile = deltaGlider();

  const terminal::RouteEnergyState none =
      e.update(plan::Route{}, 15000.0, 1.0, profile.taemAoa);
  CHECK(!none.valid);
  CHECK_NEAR(none.speedbrake, 0.0, 1e-12);
  CHECK_NEAR(none.aoa, profile.taemAoa, 1e-12);

  // A band of zero width is the same answer rather than a division.
  const terminal::RouteEnergyState flat =
      e.update(belowInterface(10000.0, 10000.0), 15000.0, 1.0, profile.taemAoa);
  CHECK(!flat.valid);
  CHECK_NEAR(flat.speedbrake, 0.0, 1e-12);
}

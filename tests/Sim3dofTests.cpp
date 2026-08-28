// The harness's attitude dynamics, which is the part of it that was missing.
//
// Until 2026-08-27 the 3-DOF model advanced the angle of attack with a bounded
// servo and no aerodynamic pitching moment at all. It reproduced the LAG of a
// slew and nothing else: no standing offset, and above all no loss of the
// attitude. The harness was scoring entries reaching 15 kPa for a vehicle whose
// measured holding limit is 3900 Pa, which made every number it produced about
// the entry corridor worthless.
//
// These tests exist so that cannot come back silently. Each one prints the
// condition it ran at, because a settled angle of attack means nothing without
// the dynamic pressure it settled at, and the trajectory moves while the test
// runs.

#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>

#include "TestFramework.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/sim3dof/Sim3dof.h"

using namespace deorb;

namespace {

constexpr double kDeg = 3.14159265358979323846 / 180.0;

bool loadShipped(VehicleProfile &profile, std::string &error) {
  std::ifstream in(DEORB_DELTAGLIDER_PROFILE);
  if (!in) {
    error = "cannot open " DEORB_DELTAGLIDER_PROFILE;
    return false;
  }
  return loadVehicleProfile(in, profile, error);
}

PlanetModel earth() {
  PlanetModel p;
  p.mu = 3.986004418e14;
  p.meanRadius = 6371000.0;
  p.rotationRate = 7.2921159e-5;
  p.surfaceDensity = 1.225;
  p.scaleHeight = 7200.0;
  p.speedOfSoundSL = 340.0;
  return p;
}

struct Run {
  double aoa = 0.0;        // where it ended [deg]
  double dynPressure = 0.0;  // where it ended [Pa]
};

// Puts the vehicle at the altitude that produces a chosen dynamic pressure,
// starts it at a chosen attitude, and holds one command for a short while.
//
// Short deliberately. The trajectory is free and the pressure moves with it, so
// a long run stops being an experiment about the pitch axis and becomes one
// about wherever the vehicle happened to fly to. Twenty seconds is several
// times the time the axis needs to reach a commanded attitude and short enough
// that the pressure is still recognisably the one asked for.
Run hold(const VehicleProfile &vehicle, double dynPressure, double startDeg,
         double commandDeg, double seconds = 20.0) {
  const PlanetModel planet = earth();
  const double speed = 4000.0;
  const double density = 2.0 * dynPressure / (speed * speed);

  sim3dof::InitialConditions ic;
  ic.latitude = 0.5;
  ic.altitude = -planet.scaleHeight * std::log(density / planet.surfaceDensity);
  ic.speed = speed;
  ic.fpa = 0.0;
  ic.heading = 1.5;
  ic.mass = 14400.0;
  ic.aoa = startDeg * kDeg;

  sim3dof::Model model(planet, vehicle);
  model.reset(ic);

  Command command;
  command.aoa = commandDeg * kDeg;
  command.bank = 0.0;
  const double dt = 0.05;
  for (int i = 0; i < static_cast<int>(seconds / dt); ++i) model.step(command, dt);

  Run r;
  r.aoa = model.state().aoa / kDeg;
  r.dynPressure = model.state().dynPressure;
  std::printf("      start %4.1f deg at %6.0f Pa, command %4.1f  ->  %6.2f deg at %6.0f Pa\n",
              startDeg, dynPressure, commandDeg, r.aoa, r.dynPressure);
  return r;
}

}  // namespace

// Below the measured holding pressure the attitude is simply held. If this
// fails the model has become pessimistic and will reject entries that fly.
TEST(TheModelHoldsTheEntryAttitudeBelowTheHoldingPressure) {
  VehicleProfile vehicle;
  std::string error;
  CHECK(loadShipped(vehicle, error));
  CHECK(error.empty());

  const Run r = hold(vehicle, 1000.0, 40.0, 40.0);
  CHECK(r.dynPressure < vehicle.pitchAuthority.limit(40.0 * kDeg));
  CHECK(std::fabs(r.aoa - 40.0) < 2.0);
}

// Above it the nose falls, with nothing in the model told to make it fall. This
// is the behaviour Orbiter shows and the old model could not.
TEST(TheModelLosesTheEntryAttitudeAboveTheHoldingPressure) {
  VehicleProfile vehicle;
  std::string error;
  CHECK(loadShipped(vehicle, error));
  CHECK(error.empty());

  const double limit = vehicle.pitchAuthority.limit(40.0 * kDeg);
  CHECK(limit > 0.0);

  const Run r = hold(vehicle, 2.5 * limit, 40.0, 40.0);
  CHECK(r.aoa < 30.0);
}

// The limit is a curve and its minimum is not at the entry attitude. Twenty
// degrees is where the wing's lift coefficient peaks, so it is where the
// nose-down moment peaks, and it sits between level flight and the entry
// attitude. A model carrying only the entry attitude's number would pass both
// tests above and still be wrong here.
TEST(TheWorstAttitudeToHoldIsNotTheEntryAttitude) {
  VehicleProfile vehicle;
  std::string error;
  CHECK(loadShipped(vehicle, error));
  CHECK(error.empty());

  CHECK(vehicle.pitchAuthority.limit(22.5 * kDeg) <
        vehicle.pitchAuthority.limit(40.0 * kDeg));
}

// The trough is a barrier, not a soft spot, and this is the operational
// consequence of the shape.
//
// A vehicle that reaches the atmosphere already at forty degrees holds it, as
// the first test shows. A vehicle asked to acquire forty degrees from level
// flight in the same air cannot: it has to pass through twenty, where the
// holding limit is half what it is at either end, and it stops there. The two
// runs differ in nothing but where the nose started.
//
// It is why the entry attitude must be established in vacuum, and why an entry
// that has once lost the attitude does not get it back while the pressure is
// up. Orbiter shows exactly that: the flight of 2026-08-25 lost the nose and
// sat at fourteen degrees for the rest of the entry.
TEST(TheTroughBlocksTheClimbToTheEntryAttitude) {
  VehicleProfile vehicle;
  std::string error;
  CHECK(loadShipped(vehicle, error));
  CHECK(error.empty());

  // Between the two limits: too much pressure to pass through twenty degrees,
  // not enough to disturb forty. That gap is the whole phenomenon, so the test
  // has to sit inside it rather than pick a round number.
  const double trough = vehicle.pitchAuthority.limit(22.5 * kDeg);
  const double atEntry = vehicle.pitchAuthority.limit(40.0 * kDeg);
  CHECK(trough < atEntry);
  const double between = 0.5 * (trough + atEntry);

  const Run climbing = hold(vehicle, between, 0.0, 40.0);
  CHECK(climbing.aoa < 25.0);

  const Run arriving = hold(vehicle, between, 40.0, 40.0);
  CHECK(arriving.aoa > 35.0);
}

// The angle of attack is the pitch attitude less the flight path angle. A model
// that integrates the body rate straight into the angle of attack cannot show a
// vehicle whose nose is still while its trajectory bends, and that term is what
// keeps a lost attitude falling away instead of quietly settling.
TEST(TheFlightPathAngleEntersTheAngleOfAttack) {
  VehicleProfile vehicle;
  std::string error;
  CHECK(loadShipped(vehicle, error));
  CHECK(error.empty());

  const PlanetModel planet = earth();
  sim3dof::InitialConditions ic;
  ic.latitude = 0.5;
  ic.altitude = 60000.0;
  ic.speed = 5000.0;
  ic.fpa = -0.05;
  ic.heading = 1.5;
  ic.mass = 13000.0;
  ic.aoa = vehicle.entryAoa;

  sim3dof::Model model(planet, vehicle);
  model.reset(ic);

  Command command;
  command.aoa = vehicle.entryAoa;
  command.bank = 0.0;
  double worstFpaRate = 0.0;
  double previousFpa = model.state().fpa;
  const double dt = 0.05;
  for (int i = 0; i < 4000; ++i) {
    model.step(command, dt);
    worstFpaRate = std::max(worstFpaRate, std::fabs((model.state().fpa - previousFpa) / dt));
    previousFpa = model.state().fpa;
  }
  // The trajectory has to actually bend, or the test proves nothing about the
  // coupling it exists to check.
  CHECK(worstFpaRate > 1.0e-4);
  // And the vehicle must still be flying rather than have been driven to a
  // nonsense attitude by the coupling.
  CHECK(model.state().aoa > -20.0 * kDeg);
  CHECK(model.state().aoa < 70.0 * kDeg);
}

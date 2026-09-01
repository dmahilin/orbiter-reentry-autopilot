// Prints what a vehicle profile actually implies, so the numbers can be read
// rather than guessed at.
//
// First piece of the batch harness. It needs no Orbiter and no graphics, which
// is the whole point: the reference profile and its footprint are core
// properties and must be inspectable without starting a simulator.
//
//   deorb_report <profile.cfg> [entry_speed] [entry_altitude]

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

#include "deorb/core/guidance/DragProfile.h"

namespace {

// Earth as Orbiter models it. The report takes the planet as a fixed
// assumption because it is a development aid; the flight code reads the planet
// from the simulator.
deorb::PlanetModel earth() {
  deorb::PlanetModel p;
  p.meanRadius = 6371000.0;
  p.mu = 3.986004418e14;
  p.rotationRate = 7.292115e-5;
  p.surfaceDensity = 1.225;
  p.scaleHeight = 8500.0;
  p.speedOfSoundSL = 340.0;
  return p;
}

}  // namespace

int main(int argc, char **argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: %s <profile.cfg> [entry_speed] [entry_altitude]\n", argv[0]);
    return 2;
  }

  const double entrySpeed = argc > 2 ? std::atof(argv[2]) : 7800.0;
  const double entryAltitude = argc > 3 ? std::atof(argv[3]) : 100000.0;
  const double mass = argc > 4 ? std::atof(argv[4]) : 15470.0;

  std::ifstream in(argv[1]);
  if (!in) {
    std::fprintf(stderr, "cannot open %s\n", argv[1]);
    return 1;
  }

  deorb::VehicleProfile vehicle;
  std::string error;
  if (!deorb::loadVehicleProfile(in, vehicle, error)) {
    std::fprintf(stderr, "%s\n", error.c_str());
    return 1;
  }

  std::vector<std::string> missing;
  if (!vehicle.validate(missing)) {
    std::fprintf(stderr, "profile incomplete, %d keys missing, first is %s\n",
                 static_cast<int>(missing.size()), missing.front().c_str());
    return 1;
  }

  const deorb::PlanetModel planet = earth();
  const double sound = planet.speedOfSoundSL;
  deorb::guidance::DragProfile dp;
  dp.configure(vehicle.guidance, planet, vehicle);
  // Without a flight condition the load factor ceiling cannot be computed and
  // the reference falls back to the equilibrium drag alone.
  dp.setFlightCondition(mass, vehicle.entryAoa, entrySpeed / sound, entrySpeed);

  const double radius = planet.meanRadius + entryAltitude;

  std::printf("profile          : %s\n", vehicle.name.c_str());
  std::printf("entry interface  : %.0f m/s at %.0f km\n", entrySpeed, entryAltitude / 1000.0);
  std::printf("entry attitude   : %.1f deg, L/D %.2f at Mach %.1f\n\n",
              vehicle.entryAoa * 180.0 / 3.14159265358979323846,
              vehicle.aero.liftToDrag(entrySpeed / sound, vehicle.entryAoa),
              entrySpeed / sound);

  const double taemSpeed = vehicle.guidance.taemMach * sound;
  const deorb::guidance::Footprint fp = dp.footprint(entrySpeed, radius);
  const double nominal = dp.predictedRange(entrySpeed, taemSpeed, radius);
  std::printf("footprint from the entry interface\n");
  std::printf("  shortest range : %8.0f km  (profile scale %.2f)\n",
              fp.minRange / 1000.0, vehicle.guidance.maxProfileScale);
  std::printf("  nominal range  : %8.0f km  (profile scale 1.00)\n", nominal / 1000.0);
  std::printf("  longest range  : %8.0f km  (profile scale %.2f)\n",
              fp.maxRange / 1000.0, vehicle.guidance.minProfileScale);
  std::printf("  crossrange     : %8.0f km  bound, one reversal at %.0f deg of bank\n",
              fp.maxCrossrange / 1000.0,
              vehicle.maxBankAngle * 180.0 / 3.14159265358979323846);
  std::printf("  usable         : %8.0f km  what targeting may aim into, margin %.2f\n\n",
              fp.usableCrossrange / 1000.0, vehicle.guidance.crossrangeMargin);

  std::printf("reference drag profile\n");
  std::printf("   speed   mach     phase          D_ref   hdot_ref   scale-1 range\n");
  for (double v = entrySpeed; v >= taemSpeed - 1.0; v -= 500.0) {
    std::printf("  %6.0f  %5.1f   %-12s  %6.2f   %8.1f   %8.0f km\n", v, v / sound,
                deorb::phaseName(dp.phaseForVelocity(v)), dp.drag(v, radius),
                dp.altitudeRate(v, radius),
                dp.predictedRange(v, taemSpeed, radius) / 1000.0);
  }

  return 0;
}

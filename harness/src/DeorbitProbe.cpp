// Runs the deorbit solver on one stated vehicle state and prints what it did
// with every ignition point it looked at.
//
// The MFD can only say "no ignition point reaches the acceptance window",
// because that is all a one-line status can say. The question that actually
// needs answering is which constraint did the rejecting, and whether it was the
// same one at every ignition point or different ones at different points. Those
// have different fixes, and guessing between them costs a simulator run each
// time.
//
// Takes the state in the same terms the adapter reads out of Orbiter and writes
// to the log, so a failing flight is reproduced by copying one log line.
//
//   deorb_probe <profile.cfg> --state <lat> <lon> <alt> <groundspeed> <fpa> <hdg>
//                             --target <lat> <lon> <hdg>
//                             [--budget <m/s>] [--mass <kg>] [--all]
//
// Angles in degrees, distances in metres.

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

#include <memory>

#include "deorb/core/Autopilot.h"
#include "deorb/core/deorbit/DeorbitSolver.h"
#include "deorb/core/guidance/DragProfileGuidance.h"
#include "deorb/core/nav/Nav.h"
#include "deorb/core/terminal/TaemTerminal.h"

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

// Earth as Orbiter models it, matching deorb_report. A probe is a development
// aid; the flight code reads the planet from the simulator.
deorb::PlanetModel earth() {
  deorb::PlanetModel p;
  p.meanRadius = 6371000.0;
  p.mu = 3.986004418e14;
  p.rotationRate = 7.292115e-5;
  p.surfaceDensity = 1.225;
  p.scaleHeight = 8500.0;
  p.speedOfSoundSL = 340.0;

  // The sampled atmosphere, because the capture corridor integrates a pass
  // through it. On the exponential fallback the probe would compute a different
  // corridor than the flight and answer a different question.
  std::ifstream atm("config/planets/Earth.atm");
  std::string error;
  if (atm) deorb::loadAtmosphere(atm, p, error);
  return p;
}

// The same local basis Nav.cpp builds, so a heading given to this probe means
// exactly what a heading printed by the adapter means.
void horizon(double lat, double lon, deorb::Vec3 &up, deorb::Vec3 &east, deorb::Vec3 &north) {
  const double cl = std::cos(lat), sl = std::sin(lat);
  const double co = std::cos(lon), so = std::sin(lon);
  up = {cl * co, cl * so, sl};
  east = {-so, co, 0.0};
  north = cross(up, east);
}

double arg(int argc, char **argv, const char *name, int index, double fallback) {
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], name) == 0 && i + index < argc) return std::atof(argv[i + index]);
  }
  return fallback;
}

bool has(int argc, char **argv, const char *name) {
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], name) == 0) return true;
  }
  return false;
}

}  // namespace

int main(int argc, char **argv) {
  if (argc < 2) {
    std::fprintf(stderr,
                 "usage: %s <profile.cfg> --state <lat> <lon> <alt> <gs> <fpa> <hdg>"
                 " --target <lat> <lon> <hdg> [--budget <m/s>] [--mass <kg>] [--all]\n",
                 argv[0]);
    return 2;
  }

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

  const deorb::PlanetModel planet = earth();

  deorb::Target target;
  target.lat = arg(argc, argv, "--target", 1, 28.6156) * kDeg;
  target.lon = arg(argc, argv, "--target", 2, -80.6944) * kDeg;
  target.heading = arg(argc, argv, "--target", 3, 330.1) * kDeg;
  target.valid = true;

  const double lat = arg(argc, argv, "--state", 1, 0.0) * kDeg;
  const double lon = arg(argc, argv, "--state", 2, 0.0) * kDeg;
  const double alt = arg(argc, argv, "--state", 3, 200000.0);
  const double gs = arg(argc, argv, "--state", 4, 7400.0);
  const double fpa = arg(argc, argv, "--state", 5, 0.0) * kDeg;
  const double hdg = arg(argc, argv, "--state", 6, 90.0) * kDeg;
  const double budget = arg(argc, argv, "--budget", 1, 300.0);
  const double mass = arg(argc, argv, "--mass", 1, 15470.0);

  deorb::Vec3 up, east, north;
  horizon(lat, lon, up, east, north);
  const double radius = planet.meanRadius + alt;

  deorb::nav::StateVector fixed;
  fixed.position = deorb::nav::sphericalToCartesian(lat, lon, radius);
  fixed.velocity = up * (gs * std::sin(fpa)) + north * (gs * std::cos(fpa) * std::cos(hdg)) +
                   east * (gs * std::cos(fpa) * std::sin(hdg));

  // The guidance is asked for its footprint exactly as the autopilot asks,
  // because the acceptance window has to be the same window or the probe is
  // answering a different question than the flight asked.
  deorb::VehicleState state;
  state.lat = lat;
  state.lon = lon;
  state.altitude = alt;
  state.radius = radius;
  state.position = fixed.position;
  state.groundVelocity = fixed.velocity;
  state.groundSpeed = gs;
  state.fpa = fpa;
  state.heading = hdg;
  state.airVelocity = fixed.velocity;
  state.airspeed = gs;
  // Mach as Orbiter reports it, not as a sea-level speed of sound implies.
  //
  // At two hundred kilometres Orbiter's thermosphere is hot enough that the
  // speed of sound is about six hundred metres per second, so the vehicle is at
  // Mach 12 and not the Mach 22 a sea-level figure gives. The reference profile
  // reads lift over drag off Mach, so the two disagree about the shape of the
  // whole footprint, and the probe then clears an engagement the flight refuses.
  state.mach = arg(argc, argv, "--mach", 1, gs / planet.speedOfSoundSL);
  state.mass = mass;

  // The flight's own autopilot, engaged the way the MFD engages it, and then
  // asked what problem it posed. Rebuilding the problem here by hand is what
  // made this probe disagree with the flight: the acceptance window depends on
  // the terminal range the autopilot asks its terminal strategy for before it
  // ever calls the solver, and no amount of copying constants reproduces that.
  deorb::Autopilot autopilot;
  autopilot.setGuidance(std::make_unique<deorb::guidance::DragProfileGuidance>());
  autopilot.setTerminal(std::make_unique<deorb::terminal::TaemTerminal>());
  autopilot.setProfile(vehicle);
  autopilot.setPlanet(planet);
  autopilot.setTarget(target);
  autopilot.setDeorbitBudget(budget, arg(argc, argv, "--thrust-accel", 1, 0.0));

  const bool accepted = autopilot.engage(state);
  deorb::deorbit::Problem problem = autopilot.deorbitProblem();
  std::printf("engage           : %s, %s%c", accepted ? "accepted" : "REFUSED",
              autopilot.status().c_str(), 10);

  // The window can be stated instead of taken from the profile, so a problem
  // posed by a unit test can be reproduced here exactly rather than
  // approximately. A probe that answers a slightly different question than the
  // failure is worse than no probe.
  if (has(argc, argv, "--window")) {
    problem.minRange = arg(argc, argv, "--window", 1, problem.minRange);
    problem.maxRange = arg(argc, argv, "--window", 2, problem.maxRange);
    problem.maxCrossrange = arg(argc, argv, "--window", 3, problem.maxCrossrange);
    problem.desiredRange = 0.5 * (problem.minRange + problem.maxRange);
  }
  if (has(argc, argv, "--aim")) problem.desiredRange = arg(argc, argv, "--aim", 1, 0.0);

  // The same lead the autopilot uses, so the probe answers the flight's
  // question. Without it the probe would happily report an ignition point the
  // vehicle cannot turn in time to make.
  if (has(argc, argv, "--lead")) problem.minLeadTime = arg(argc, argv, "--lead", 1, 300.0);
  if (has(argc, argv, "--interface")) {
    problem.entryAltitude = arg(argc, argv, "--interface", 1, problem.entryAltitude);
  }

  const double toSite =
      deorb::nav::greatCircleRange(lat, lon, target.lat, target.lon, planet.meanRadius);

  std::printf("vehicle          : %s, budget %.0f m/s\n", vehicle.name.c_str(), budget);
  std::printf("state            : lat %.3f lon %.3f alt %.0f km, ground %.0f m/s, hdg %.1f\n",
              lat / kDeg, lon / kDeg, alt / 1000.0, gs, hdg / kDeg);
  std::printf("site             : lat %.3f lon %.3f, %.0f km away now\n", target.lat / kDeg,
              target.lon / kDeg, toSite / 1000.0);
  std::printf("entry interface  : %.0f km\n", problem.entryAltitude / 1000.0);
  std::printf("acceptance window: range %.0f to %.0f km, aiming %.0f km, crossrange %.0f km\n\n",
              problem.minRange / 1000.0, problem.maxRange / 1000.0, problem.desiredRange / 1000.0,
              problem.maxCrossrange / 1000.0);

  // Sweep mode: one ignition point, the range against the burn size. The
  // velocity search is a bisection, and a bisection is only allowed if the
  // residual is monotone, so the shape of this curve is the thing that decides
  // whether the search is legitimate rather than merely usually lucky.
  if (has(argc, argv, "--sweep")) {
    const double t = arg(argc, argv, "--sweep", 1, 1620.0);
    std::printf("sweep at ignition %.0f s\n", t);
    std::printf("      dV    t_entry     range    cross   note\n");
    for (double dv = 10.0; dv <= budget; dv *= 1.3) {
      const deorb::deorbit::Solution at = deorb::deorbit::evaluate(fixed, problem, t, dv);
      std::printf("  %6.0f     %6.0f  %8.0f  %7.0f   %s\n", dv, at.timeToEntry,
                  at.entryRange / 1000.0, at.entryCrossrange / 1000.0,
                  at.valid ? "" : at.failure);
    }
    return 0;
  }

  std::vector<deorb::deorbit::Sample> samples;
  const deorb::deorbit::Solution best = deorb::deorbit::solve(fixed, problem, &samples);

  std::printf("  t_ign     dV   t_entry    range   cross   verdict\n");
  int kept = 0;
  for (const deorb::deorbit::Sample &s : samples) {
    const bool ok = s.solved && s.candidate.valid && s.rejected[0] == 0;
    if (ok) ++kept;
    if (!ok && !has(argc, argv, "--all")) continue;
    std::printf("  %6.0f %6.0f    %6.0f %8.0f %7.0f   %s\n", s.timeToIgnition, s.candidate.deltaV,
                s.candidate.timeToEntry, s.candidate.entryRange / 1000.0,
                s.candidate.entryCrossrange / 1000.0, ok ? "accepted" : s.rejected);
  }

  // A tally of the reasons, because with a hundred and eighty ignition points
  // the shape of the failure is in which reason dominates, not in any one line.
  std::printf("\n%d of %d ignition points accepted\n", kept, static_cast<int>(samples.size()));
  std::vector<std::pair<std::string, int> > tally;
  for (const deorb::deorbit::Sample &s : samples) {
    if (s.solved && s.candidate.valid && s.rejected[0] == 0) continue;
    const std::string why = s.rejected[0] ? s.rejected : "not solved";
    bool found = false;
    for (std::pair<std::string, int> &t : tally) {
      if (t.first == why) {
        ++t.second;
        found = true;
        break;
      }
    }
    if (!found) tally.push_back(std::make_pair(why, 1));
  }
  for (const std::pair<std::string, int> &t : tally) {
    std::printf("  %4d  %s\n", t.second, t.first.c_str());
  }

  std::printf("\n");
  if (!best.valid) {
    std::printf("SOLVER FAILED: %s\n", best.failure);
    return 1;
  }
  std::printf("ignition in %.0f s, %.1f m/s retrograde, burn %.0f s\n", best.timeToIgnition,
              best.deltaV, best.burnDuration);
  std::printf("interface at %.0f s: lat %.3f lon %.3f, %.0f m/s, fpa %.2f deg\n", best.timeToEntry,
              best.entryLat / kDeg, best.entryLon / kDeg, best.entrySpeed, best.entryFpa / kDeg);
  std::printf("range to fly %.0f km, crossrange %.0f km\n", best.entryRange / 1000.0,
              best.entryCrossrange / 1000.0);

  // The interface state in the form the scenario generator takes, so an entry
  // only scenario can be built from the state a deorbit actually produces
  // rather than from one written by hand alongside it. Two scenarios that
  // describe different flights are two chances to debug the wrong one.
  std::printf("\n  scenario_state.py --at %.4f %.4f %.0f %.1f %.4f %.4f\n", best.entryLat / kDeg,
              best.entryLon / kDeg, problem.entryAltitude, best.entrySpeed, best.entryFpa / kDeg,
              best.entryHeading / kDeg);
  return 0;
}

// Prints the plan a state produces, as JSON.
//
// The plan is a value and nothing flies it yet, so the only way to look at it
// is to ask for it and print it. This is that: give it a vehicle profile, a
// state and a runway, and it emits the boundary chain and the entry reference
// sample by sample.
//
// It exists so the plan can be READ before it is ever allowed to steer, which
// is the whole discipline of this rework: the previous attempt built a
// mechanism, steered with it, and needed four dispersion grids and a revert to
// find out its premise was wrong.

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "deorb/core/Types.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/core/nav/Nav.h"
#include "deorb/core/nav/Runway.h"
#include "deorb/core/plan/EntryChain.h"
#include "deorb/core/plan/Planner.h"
#include "deorb/core/plan/TerminalChain.h"
#include "deorb/core/terminal/TaemTerminal.h"

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

struct Options {
  std::string profilePath;
  std::string basePath = "C:/Orbiter2024/Config/Earth/Base/Habana.cfg";
  double baseLatDeg = 22.9892;
  double baseLonDeg = -82.4092;
  double baseElevation = 64.0;
  double speed = 7550.0;
  double altitude = 93000.0;
  double mass = 13100.0;
  double rangeKm = 8200.0;
  double crossKm = 0.0;
  int end = 0;
  int side = -1;
  // Place the vehicle explicitly rather than on the chosen end's own axis.
  // Without this every approach is evaluated from a different position - its
  // own straight-in - and the four come out identical, which compares nothing.
  double latDeg = 1e9;
  double lonDeg = 1e9;
};

bool parse(int argc, char **argv, Options &out) {
  if (argc < 2) {
    std::fprintf(stderr,
                 "usage: deorb_plan <profile.cfg> [--speed m/s] [--alt m] [--mass kg]\n"
                 "                  [--range km] [--cross km] [--end 0|1] [--side -1|1]\n"
                 "                  [--base path] [--baselat deg] [--baselon deg] [--baseelev m]\n");
    return false;
  }
  out.profilePath = argv[1];
  for (int i = 2; i + 1 < argc; i += 2) {
    const std::string key = argv[i];
    const std::string val = argv[i + 1];
    const double v = std::atof(val.c_str());
    if (key == "--speed") out.speed = v;
    else if (key == "--alt") out.altitude = v;
    else if (key == "--mass") out.mass = v;
    else if (key == "--range") out.rangeKm = v;
    else if (key == "--cross") out.crossKm = v;
    else if (key == "--end") out.end = static_cast<int>(v);
    else if (key == "--side") out.side = v >= 0 ? 1 : -1;
    else if (key == "--lat") out.latDeg = v;
    else if (key == "--lon") out.lonDeg = v;
    else if (key == "--base") out.basePath = val;
    else if (key == "--baselat") out.baseLatDeg = v;
    else if (key == "--baselon") out.baseLonDeg = v;
    else if (key == "--baseelev") out.baseElevation = v;
    else { std::fprintf(stderr, "unknown option %s\n", key.c_str()); return false; }
  }
  if (out.rangeKm > 40000.0) {
    std::fprintf(stderr, "--range is in kilometres; %.0f is larger than the planet\n", out.rangeKm);
    return false;
  }
  return true;
}

}  // namespace

int main(int argc, char **argv) {
  Options opt;
  if (!parse(argc, argv, opt)) return 2;

  std::ifstream in(opt.profilePath);
  if (!in) { std::fprintf(stderr, "cannot open %s\n", opt.profilePath.c_str()); return 2; }

  deorb::VehicleProfile vehicle;
  std::string error;
  if (!deorb::loadVehicleProfile(in, vehicle, error)) {
    std::fprintf(stderr, "profile: %s\n", error.c_str());
    return 2;
  }

  deorb::PlanetModel planet;
  planet.meanRadius = 6371000.0;
  planet.mu = 3.986004418e14;
  planet.rotationRate = 7.292115e-5;
  planet.surfaceDensity = 1.225;
  planet.scaleHeight = 8500.0;
  planet.speedOfSoundSL = 340.0;
  {
    std::ifstream atm("config/planets/Earth.atm");
    if (atm) deorb::loadAtmosphere(atm, planet, error);
  }

  std::vector<deorb::nav::Runway> runways;
  {
    std::ifstream base(opt.basePath);
    std::string baseError;
    if (!base || !deorb::nav::parseBaseRunways(base, opt.baseLatDeg * kDeg, opt.baseLonDeg * kDeg,
                                               planet.meanRadius, opt.baseElevation, runways,
                                               baseError) ||
        runways.empty()) {
      std::fprintf(stderr, "cannot read runways from %s: %s\n", opt.basePath.c_str(),
                   baseError.c_str());
      return 2;
    }
  }
  std::size_t longest = 0;
  for (std::size_t i = 1; i < runways.size(); ++i) {
    if (runways[i].length > runways[longest].length) longest = i;
  }
  const deorb::nav::Runway &runway = runways[longest];
  const deorb::Target target = runway.target(opt.end);

  // The alignment geometry, from the terminal strategy that already computes it
  // without any vehicle state.
  deorb::terminal::TaemTerminal terminal;
  if (!terminal.configure(vehicle, planet, error)) {
    std::fprintf(stderr, "terminal: %s\n", error.c_str());
    return 2;
  }

  // The state, placed the requested ground distance back along the approach
  // bearing so the geometry is the one the plan is for.
  deorb::VehicleState state;
  state.mass = opt.mass;
  state.groundSpeed = opt.speed;
  state.airspeed = opt.speed;
  state.altitude = opt.altitude;
  state.radius = planet.meanRadius + opt.altitude;
  state.mach = opt.speed / planet.speedOfSoundSL;
  state.aoa = vehicle.entryAoa;
  state.heading = target.heading;
  if (opt.latDeg < 1e8 && opt.lonDeg < 1e8) {
    state.lat = opt.latDeg * kDeg;
    state.lon = opt.lonDeg * kDeg;
  } else {
    deorb::nav::destination(target.lat, target.lon, target.heading + kPi, opt.rangeKm * 1000.0,
                            planet.meanRadius, state.lat, state.lon);
  }

  deorb::plan::PlanRequest request;
  request.state = state;
  request.planet = planet;
  request.vehicle = vehicle;
  request.hac = terminal.hacGeometry();
  request.runway = runway;
  request.runwayEnd = opt.end;
  request.hacSide = opt.side;
  request.crossrangeTarget = opt.crossKm * 1000.0;
  request.reference.configure(vehicle.guidance, planet, vehicle);
  request.reference.setFlightCondition(state.mass, vehicle.entryAoa, state.mach, state.groundSpeed);

  const deorb::plan::FlightPlan flightPlan = deorb::plan::buildFlightPlan(request);

  // The entry reference sample by sample, for a plot. Rebuilt with the same
  // arguments the planner used, because FlightPlan carries boundaries and not
  // the sweep between them.
  double turnAngle = 0.0;
  const double detour = deorb::plan::approachDetour(runway, opt.end, opt.side, request.hac,
                                                    state.lat, state.lon, planet.meanRadius,
                                                    turnAngle);
  // The entry sweep, built with the SAME arguments the plan used, and not with
  // arguments of this tool's own choosing.
  //
  // It used to end at hac.finalDistance + detour and to solve a lateral
  // excursion, while the plan beside it ended at the aim's ground track and
  // held a corridor. The two then printed different range-to-go at every speed
  // and different crossranges - 35273 m against 117804, and 3174 km of offset
  // against nothing - in one document, under headings that gave no hint they
  // were about different trajectories. A report is worth less than nothing when
  // it disagrees with the thing it reports on.
  const double planTerminalRange = flightPlan.aim.valid
                                       ? flightPlan.aim.window.trackLength
                                       : request.hac.finalDistance + detour;
  const deorb::plan::EntryChain entry = deorb::plan::buildEntryChain(
      request.reference, vehicle, state.mass, vehicle.entryAoa, state.mach, state.groundSpeed,
      state.radius, planTerminalRange, request.crossrangeTarget,
      flightPlan.aim.valid ? vehicle.guidance.lateralCorridor : 0.0);

  std::printf("{\n");
  std::printf("  \"runway\": {\"name\": \"%s\", \"designator\": %d, \"length\": %.0f, "
              "\"end\": %d, \"side\": %d, \"turn_deg\": %.1f, \"detour_m\": %.0f},\n",
              runway.baseName.c_str(), runway.designator(opt.end), runway.length, opt.end,
              opt.side, turnAngle / kDeg, detour);
  std::printf("  \"state\": {\"speed\": %.1f, \"alt\": %.0f, \"mass\": %.0f, \"mach\": %.2f, "
              "\"range_km\": %.1f},\n", state.groundSpeed, state.altitude, state.mass, state.mach,
              opt.rangeKm);
  std::printf("  \"closed\": %s,\n", flightPlan.closed ? "true" : "false");
  if (!flightPlan.closed && flightPlan.refusal.stated) {
    std::printf("  \"refusal\": {\"name\": \"%s\", \"margin\": %.1f, \"units\": \"%s\"},\n",
                flightPlan.refusal.name, flightPlan.refusal.margin, flightPlan.refusal.units);
  }

  // The aim: where the plan says the entry has to end, and the height band that
  // is inside the capture zone there. Everything in the chain is built
  // backwards from it, so it is printed before the chain.
  std::printf("  \"aim\": ");
  if (!flightPlan.aim.valid) {
    std::printf("null,\n");
  } else {
    const deorb::plan::CaptureWindow &w = flightPlan.aim.window;
    std::printf("{\"lat\": %.5f, \"lon\": %.5f, \"hdg\": %.2f, "
                "\"low\": %.0f, \"high\": %.0f, \"track_km\": %.2f,\n"
                "    \"turn_deg\": %.1f, \"tangent_km\": %.2f, \"cone_deg\": %.1f, "
                "\"turn\": \"%s\", \"end\": %d, \"side\": %d},\n",
                flightPlan.aim.lat / kDeg, flightPlan.aim.lon / kDeg,
                flightPlan.aim.heading / kDeg, w.heightLow, w.heightHigh,
                w.trackLength / 1000.0, w.turnAngle / kDeg, w.tangentLength / 1000.0,
                w.coneAngle / kDeg, w.turnDirection > 0 ? "left" : "right",
                w.runwayEnd, w.hacSide);
  }
  std::printf("  \"approach\": {\"end\": %d, \"side\": %d},\n",
              flightPlan.runwayEnd, flightPlan.hacSide);

  std::printf("  \"boundaries\": [\n");
  for (std::size_t i = 0; i < flightPlan.boundaries.size(); ++i) {
    const deorb::plan::BoundaryState &b = flightPlan.boundaries[i];
    std::printf("    {\"name\": \"%s\", \"range\": %.1f, \"height\": %.1f, "
                "\"speed\": %.1f, \"cross\": %.1f, \"energy\": %.1f, "
                "\"lat\": %.5f, \"lon\": %.5f, \"hdg\": %.2f}%s\n",
                deorb::plan::milestoneName(b.milestone), b.rangeToGo, b.height,
                b.speed, b.crossTrack, b.energyHeight,
                b.lat / kDeg, b.lon / kDeg, b.heading / kDeg,
                i + 1 < flightPlan.boundaries.size() ? "," : "");
  }
  std::printf("  ],\n");

  std::printf("  \"reversals\": [");
  for (std::size_t i = 0; i < flightPlan.reversalSpeeds.size(); ++i) {
    std::printf("%s%.1f", i ? ", " : "", flightPlan.reversalSpeeds[i]);
  }
  std::printf("],\n");

  std::printf("  \"entry\": [\n");
  for (std::size_t i = 0; i < entry.samples.size(); ++i) {
    const deorb::plan::EntrySample &s = entry.samples[i];
    std::printf("    {\"v\": %.1f, \"h\": %.0f, \"r\": %.0f, \"d\": %.4f, \"psi\": %.4f, "
                "\"y\": %.0f, \"sign\": %.0f}%s\n",
                s.speed, s.height, s.rangeToGo, s.drag, s.heading, s.crossTrack, s.bankSign,
                i + 1 < entry.samples.size() ? "," : "");
  }
  std::printf("  ]\n}\n");
  return 0;
}

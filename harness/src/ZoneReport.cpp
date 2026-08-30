// The TAEM handover zone, computed by the machinery that flies.
//
// The zone is the set of states the terminal phase can take to touchdown, and
// the honest way to map it is to ask the code that will make that decision in
// flight: ApproachSelector::evaluate, with its own ground track around the
// alignment cone, its own glide slope inversion and its own energy corridor.
// A first version of this map was drawn from two hand-carried slopes and was
// rightly called crude; this one cannot disagree with the autopilot, because
// it IS the autopilot's test.
//
// What the selector does not model - the cost of turning onto the tangent leg,
// the S-turn's capacity, the load factor and dynamic pressure limits - is
// absent here too, by the project owner's decision of 2026-08-30, and the zone
// is optimistic by exactly those omissions.
//
// Output: JSON. For each cell of a square grid around the runway, the minimum
// required energy over the four approaches and the corridor half width that
// goes with it. The height window at any speed v then falls out as
//   [required - corridor - v^2/2g, required + corridor - v^2/2g]
// and the drawing side needs no aerodynamic knowledge at all.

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
#include "deorb/core/nav/Wind.h"
#include "deorb/core/terminal/ApproachSelector.h"
#include "deorb/core/terminal/TaemTerminal.h"

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

}  // namespace

int main(int argc, char **argv) {
  if (argc < 2) {
    std::fprintf(stderr,
                 "usage: deorb_zone <profile.cfg> [--base path] [--baselat deg] [--baselon deg]\n"
                 "                  [--baseelev m] [--half km] [--n cells]\n");
    return 2;
  }

  std::string basePath = "C:/Orbiter2024/Config/Earth/Base/Canaveral.cfg";
  double baseLatDeg = 28.58438;
  double baseLonDeg = -80.65165;
  double baseElevation = 3.0;
  double halfKm = 450.0;
  int n = 181;

  for (int i = 2; i + 1 < argc; i += 2) {
    const std::string key = argv[i];
    const std::string val = argv[i + 1];
    if (key == "--base") basePath = val;
    else if (key == "--baselat") baseLatDeg = std::atof(val.c_str());
    else if (key == "--baselon") baseLonDeg = std::atof(val.c_str());
    else if (key == "--baseelev") baseElevation = std::atof(val.c_str());
    else if (key == "--half") halfKm = std::atof(val.c_str());
    else if (key == "--n") n = std::atoi(val.c_str());
    else { std::fprintf(stderr, "unknown option %s\n", key.c_str()); return 2; }
  }

  std::ifstream in(argv[1]);
  if (!in) { std::fprintf(stderr, "cannot open %s\n", argv[1]); return 2; }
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
    std::ifstream base(basePath);
    std::string baseError;
    if (!base ||
        !deorb::nav::parseBaseRunways(base, baseLatDeg * kDeg, baseLonDeg * kDeg,
                                      planet.meanRadius, baseElevation, runways, baseError) ||
        runways.empty()) {
      std::fprintf(stderr, "cannot read runways from %s: %s\n", basePath.c_str(),
                   baseError.c_str());
      return 2;
    }
  }
  std::size_t longest = 0;
  for (std::size_t i = 1; i < runways.size(); ++i) {
    if (runways[i].length > runways[longest].length) longest = i;
  }
  const deorb::nav::Runway &runway = runways[longest];

  // The alignment geometry, from the same configure() the flight uses.
  deorb::terminal::TaemTerminal terminal;
  if (!terminal.configure(vehicle, planet, error)) {
    std::fprintf(stderr, "terminal: %s\n", error.c_str());
    return 2;
  }
  deorb::terminal::ApproachSelector selector;
  selector.configure(vehicle, planet, terminal.hacGeometry());

  deorb::nav::NoWind wind;  // calm, which is v1 atmosphere

  // The grid centre: the midpoint of the chosen runway.
  const deorb::Target a = runway.target(0);
  const deorb::Target b = runway.target(1);
  const double lat0 = 0.5 * (a.lat + b.lat);
  const double lon0 = 0.5 * (a.lon + b.lon);
  const double kN = planet.meanRadius;
  const double kE = planet.meanRadius * std::cos(lat0);
  const double half = halfKm * 1000.0;

  std::printf("{\n");
  std::printf("  \"half_km\": %.1f, \"n\": %d,\n", halfKm, n);
  std::printf("  \"runway\": {\"name\": \"%s\", \"ends\": [[%.1f, %.1f], [%.1f, %.1f]]},\n",
              runway.baseName.c_str(),
              (a.lon - lon0) * kE, (a.lat - lat0) * kN,
              (b.lon - lon0) * kE, (b.lat - lat0) * kN);
  std::printf("  \"approach_speed\": %.1f,\n", terminal.hacGeometry().approachSpeed);

  // Two grids: required energy and corridor half width, both from the best of
  // the four approaches at each cell. Best by required energy, because that is
  // the approach a low vehicle would take and the window is widest around it.
  std::printf("  \"required\": [\n");
  std::vector<std::vector<double>> corridors(n, std::vector<double>(n, 0.0));
  for (int row = 0; row < n; ++row) {
    std::printf("    [");
    for (int col = 0; col < n; ++col) {
      const double y = half - 2.0 * half * row / (n - 1);
      const double x = -half + 2.0 * half * col / (n - 1);
      deorb::VehicleState state;
      state.lat = lat0 + y / kN;
      state.lon = lon0 + x / kE;
      state.altitude = 10000.0;   // the selector's track does not depend on it
      state.groundSpeed = terminal.hacGeometry().approachSpeed;
      state.mass = 12000.0;

      double bestRequired = -1.0;
      double bestCorridor = 0.0;
      for (int end = 0; end < 2; ++end) {
        for (int side = -1; side <= 1; side += 2) {
          const deorb::terminal::ApproachOption opt =
              selector.evaluate(runway, end, side, state, wind);
          if (!opt.target.valid) continue;
          if (bestRequired < 0.0 || opt.requiredEnergy < bestRequired) {
            bestRequired = opt.requiredEnergy;
            bestCorridor = opt.corridorHalfWidth;
          }
        }
      }
      corridors[row][col] = bestCorridor;
      std::printf("%s%.0f", col ? "," : "", bestRequired);
    }
    std::printf("]%s\n", row + 1 < n ? "," : "");
  }
  std::printf("  ],\n");

  std::printf("  \"corridor\": [\n");
  for (int row = 0; row < n; ++row) {
    std::printf("    [");
    for (int col = 0; col < n; ++col) {
      std::printf("%s%.0f", col ? "," : "", corridors[row][col]);
    }
    std::printf("]%s\n", row + 1 < n ? "," : "");
  }
  std::printf("  ]\n}\n");
  return 0;
}

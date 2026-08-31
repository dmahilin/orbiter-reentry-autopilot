// The TAEM route, computed by the class that will fly it.
//
// Everything drawn from this tool comes out of plan::RouteBuilder, so a picture
// cannot disagree with the autopilot's own answer. That mattered on 2026-08-31:
// the route geometry was reviewed as drawings from a Python prototype before
// the C++ existed, and the drawings and the code must not drift apart now that
// both are here.
//
// Output: JSON. The chosen route as legs, every candidate's price, and the
// bands both models give, so a reader can see WHY one candidate won.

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
#include "deorb/core/plan/RouteBuilder.h"
#include "deorb/core/terminal/TaemTerminal.h"

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

void printLegs(const deorb::plan::Route &r) {
  std::printf("    \"legs\": [");
  for (std::size_t i = 0; i < r.legs.size(); ++i) {
    const deorb::plan::RouteLeg &leg = r.legs[i];
    std::printf("%s\n      {\"kind\": \"%s\", \"x0\": %.1f, \"y0\": %.1f, "
                "\"x1\": %.1f, \"y1\": %.1f, \"cx\": %.1f, \"cy\": %.1f, "
                "\"r\": %.1f, \"dir\": %d, \"len\": %.1f, \"v\": %.1f}",
                i ? "," : "",
                leg.kind == deorb::plan::RouteLeg::Kind::Arc ? "arc" : "line", leg.startX,
                leg.startY, leg.endX, leg.endY, leg.centreX, leg.centreY, leg.radius,
                leg.direction, leg.length, leg.entrySpeed);
  }
  std::printf("\n    ]");
}

void printRoute(const deorb::plan::Route &r, const char *name) {
  std::printf("  \"%s\": {\n", name);
  std::printf("    \"valid\": %s, \"admissible\": %s, \"pricedAsEntry\": %s,\n",
              r.valid ? "true" : "false", r.admissible ? "true" : "false",
              r.pricedAsEntry ? "true" : "false");
  std::printf("    \"end\": %d, \"side\": %d, \"firstTurn\": %d,\n", r.runwayEnd, r.coneSide,
              r.firstTurn);
  std::printf("    \"joinDistance\": %.1f, \"totalLength\": %.1f, \"entryLength\": %.1f, "
              "\"terminalLength\": %.1f,\n",
              r.joinDistance, r.totalLength, r.entryLength, r.terminalLength);
  std::printf("    \"bandLow\": %.1f, \"bandHigh\": %.1f, \"bandPosition\": %.4f, "
              "\"energy\": %.1f,\n",
              r.dissipationLeast, r.dissipationMost, r.bandPosition, r.energyAvailable);
  printLegs(r);
  std::printf("\n  }");
}

}  // namespace

int main(int argc, char **argv) {
  if (argc < 2) {
    std::fprintf(stderr,
                 "usage: deorb_route <profile.cfg> --at lat,lon --heading deg --speed m/s\n"
                 "                   --altitude m [--base path] [--end 0|1] [--alternates n]\n"
                 "\n"
                 "  --at        the vehicle, in degrees\n"
                 "  --altitude  above the mean radius\n"
                 "  --end       demand a runway end; the side is still chosen\n");
    return 2;
  }

  std::string basePath = "C:/Orbiter2024/Config/Earth/Base/Canaveral.cfg";
  double lat = 0.0, lon = 0.0, heading = 0.0, speed = 0.0, altitude = 0.0;
  int end = -1;
  int alternates = 6;
  bool haveAt = false;
  double baseLatDeg = 28.6272, baseLonDeg = -80.6205, baseElevation = 0.0;

  for (int i = 2; i < argc; ++i) {
    const char *a = argv[i];
    const char *v = (i + 1 < argc) ? argv[i + 1] : nullptr;
    if (!std::strcmp(a, "--base") && v) basePath = v, ++i;
    else if (!std::strcmp(a, "--baselat") && v) baseLatDeg = std::atof(v), ++i;
    else if (!std::strcmp(a, "--baselon") && v) baseLonDeg = std::atof(v), ++i;
    else if (!std::strcmp(a, "--baseelev") && v) baseElevation = std::atof(v), ++i;
    else if (!std::strcmp(a, "--at") && v) {
      std::sscanf(v, "%lf,%lf", &lat, &lon);
      haveAt = true;
      ++i;
    } else if (!std::strcmp(a, "--heading") && v) heading = std::atof(v), ++i;
    else if (!std::strcmp(a, "--speed") && v) speed = std::atof(v), ++i;
    else if (!std::strcmp(a, "--altitude") && v) altitude = std::atof(v), ++i;
    else if (!std::strcmp(a, "--end") && v) end = std::atoi(v), ++i;
    else if (!std::strcmp(a, "--alternates") && v) alternates = std::atoi(v), ++i;
  }
  if (!haveAt || !(speed > 0.0)) {
    std::fprintf(stderr, "deorb_route: --at and --speed are required\n");
    return 2;
  }

  deorb::VehicleProfile profile;
  {
    std::ifstream in(argv[1]);
    std::string error;
    if (!deorb::loadVehicleProfile(in, profile, error)) {
      std::fprintf(stderr, "deorb_route: %s\n", error.c_str());
      return 1;
    }
  }

  deorb::PlanetModel planet;
  planet.meanRadius = 6371000.0;
  planet.mu = 3.986004418e14;
  planet.rotationRate = 7.292115e-5;
  planet.surfaceDensity = 1.225;
  planet.scaleHeight = 8500.0;
  planet.speedOfSoundSL = 340.29;
  {
    // The sampled atmosphere, not an exponential fit: the seam speed is a
    // density lookup and a fit is wrong by kilometres where the route joins.
    std::ifstream atm("config/planets/Earth.atm");
    std::string error;
    if (!atm || !deorb::loadAtmosphere(atm, planet, error)) {
      std::fprintf(stderr, "deorb_route: no sampled atmosphere\n");
      return 1;
    }
  }

  std::vector<deorb::nav::Runway> runways;
  {
    std::ifstream base(basePath);
    std::string error;
    if (!base ||
        !deorb::nav::parseBaseRunways(base, baseLatDeg * kDeg, baseLonDeg * kDeg,
                                      planet.meanRadius, baseElevation, runways, error) ||
        runways.empty()) {
      std::fprintf(stderr, "deorb_route: cannot read runways from %s: %s\n", basePath.c_str(),
                   error.c_str());
      return 1;
    }
  }
  std::size_t longestRunway = 0;
  for (std::size_t i = 1; i < runways.size(); ++i) {
    if (runways[i].length > runways[longestRunway].length) longestRunway = i;
  }
  const deorb::nav::Runway &runway = runways[longestRunway];

  deorb::terminal::TaemTerminal taem;
  {
    std::string error;
    if (!taem.configure(profile, planet, error)) {
      std::fprintf(stderr, "deorb_route: %s\n", error.c_str());
      return 1;
    }
  }

  deorb::plan::RouteBuilder builder;
  builder.configure(profile, planet, profile.guidance, taem.hacGeometry(), runway);
  if (!builder.ready()) {
    std::fprintf(stderr, "deorb_route: the builder did not configure\n");
    return 1;
  }

  const double latR = lat * kDeg;
  const double lonR = lon * kDeg;
  const double hdgR = heading * kDeg;

  const deorb::plan::Route best = builder.build(latR, lonR, hdgR, speed, altitude, end);
  const std::vector<deorb::plan::Route> all =
      builder.candidates(latR, lonR, hdgR, speed, altitude, end);

  double px = 0.0, py = 0.0;
  builder.toPlane(latR, lonR, px, py);

  double t0x = 0.0, t0y = 0.0, t1x = 0.0, t1y = 0.0;
  builder.toPlane(runway.target(0).lat, runway.target(0).lon, t0x, t0y);
  builder.toPlane(runway.target(1).lat, runway.target(1).lon, t1x, t1y);

  double shortest = 0.0, longest = 0.0;
  builder.entryRangeBand(speed, altitude, shortest, longest);

  std::printf("{\n");
  std::printf("  \"vehicle\": {\"x\": %.1f, \"y\": %.1f, \"heading\": %.4f, \"speed\": %.1f, "
              "\"altitude\": %.1f},\n",
              px, py, hdgR, speed, altitude);
  std::printf("  \"runway\": {\"x0\": %.1f, \"y0\": %.1f, \"x1\": %.1f, \"y1\": %.1f},\n", t0x,
              t0y, t1x, t1y);
  std::printf("  \"coneDistance\": %.1f, \"coneRadius\": %.1f,\n",
              taem.hacGeometry().finalDistance, builder.joinRadius(taem.hacGeometry().finalDistance));
  std::printf("  \"entryBand\": {\"shortest\": %.1f, \"longest\": %.1f},\n", shortest, longest);
  printRoute(best, "chosen");
  std::printf(",\n  \"candidates\": [");

  // A spread of the alternatives rather than the nearest neighbours of the
  // winner, which all look the same: distinct in end, side and turn direction,
  // and separated in length.
  int shown = 0;
  std::vector<const deorb::plan::Route *> kept;
  for (const deorb::plan::Route &r : all) {
    if (shown >= alternates) break;
    bool distinct = true;
    for (const deorb::plan::Route *k : kept) {
      if (k->runwayEnd == r.runwayEnd && k->coneSide == r.coneSide &&
          k->firstTurn == r.firstTurn && std::fabs(k->totalLength - r.totalLength) < 5000.0) {
        distinct = false;
        break;
      }
    }
    if (std::fabs(r.totalLength - best.totalLength) < 1.0) distinct = false;
    if (!distinct) continue;
    kept.push_back(&r);
    std::printf("%s\n  {\n", shown ? "," : "");
    std::printf("    \"admissible\": %s, \"end\": %d, \"side\": %d, \"firstTurn\": %d,\n",
                r.admissible ? "true" : "false", r.runwayEnd, r.coneSide, r.firstTurn);
    std::printf("    \"joinDistance\": %.1f, \"totalLength\": %.1f, \"entryLength\": %.1f,\n",
                r.joinDistance, r.totalLength, r.entryLength);
    std::printf("    \"bandLow\": %.1f, \"bandHigh\": %.1f, \"bandPosition\": %.4f,\n",
                r.dissipationLeast, r.dissipationMost, r.bandPosition);
    printLegs(r);
    std::printf("\n  }");
    ++shown;
  }
  std::printf("\n  ]\n}\n");
  return 0;
}

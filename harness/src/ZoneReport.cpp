// The capture zone, computed by the class that flies it.
//
// The zone is the set of states the terminal phase can take to touchdown. This
// tool asks plan::CaptureZone for it directly, so what is drawn cannot disagree
// with what the autopilot decides: same fitting geometry, same energy corridor,
// same pressure limits, same code.
//
// An earlier version of this tool built the map out of ApproachSelector::
// evaluate, which knows nothing about the vehicle's heading and therefore never
// charged for the turn onto the tangent. That map was rightly called crude and
// is gone.
//
// Output: JSON. For each cell of a square grid around the runway, at each
// requested speed, the height window - low, high - or null where the state is
// not in the zone at any height. Plus the aim point chosen from a stated
// vehicle position, and how long choosing it took.

#include <chrono>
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
#include "deorb/core/plan/CaptureZone.h"
#include "deorb/core/terminal/TaemTerminal.h"

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

}  // namespace

int main(int argc, char **argv) {
  if (argc < 2) {
    std::fprintf(stderr,
                 "usage: deorb_zone <profile.cfg> [--base path] [--baselat deg] [--baselon deg]\n"
                 "                  [--baseelev m] [--half km] [--n cells] [--speeds a,b,c]\n"
                 "                  [--from lat,lon] [--aimspeed v]\n"
                 "\n"
                 "  --from   a vehicle position; every cell is then evaluated on the heading\n"
                 "           the great circle from there makes AT that cell, and the aim\n"
                 "           point is reported. Without it the grid uses --heading.\n"
                 "  --heading  a single heading for every cell [deg], default 70\n");
    return 2;
  }

  std::string basePath = "C:/Orbiter2024/Config/Earth/Base/Canaveral.cfg";
  double baseLatDeg = 28.58438;
  double baseLonDeg = -80.65165;
  double baseElevation = 3.0;
  double halfKm = 450.0;
  int n = 181;
  double headingDeg = 70.0;
  double aimSpeed = 700.0;
  bool haveFrom = false;
  double fromLatDeg = 0.0, fromLonDeg = 0.0;
  std::vector<double> speeds;

  for (int i = 2; i + 1 < argc; i += 2) {
    const std::string key = argv[i];
    const std::string val = argv[i + 1];
    if (key == "--base") basePath = val;
    else if (key == "--baselat") baseLatDeg = std::atof(val.c_str());
    else if (key == "--baselon") baseLonDeg = std::atof(val.c_str());
    else if (key == "--baseelev") baseElevation = std::atof(val.c_str());
    else if (key == "--half") halfKm = std::atof(val.c_str());
    else if (key == "--n") n = std::atoi(val.c_str());
    else if (key == "--heading") headingDeg = std::atof(val.c_str());
    else if (key == "--aimspeed") aimSpeed = std::atof(val.c_str());
    else if (key == "--from") {
      const std::size_t comma = val.find(',');
      if (comma == std::string::npos) { std::fprintf(stderr, "--from wants lat,lon\n"); return 2; }
      fromLatDeg = std::atof(val.substr(0, comma).c_str());
      fromLonDeg = std::atof(val.substr(comma + 1).c_str());
      haveFrom = true;
    } else if (key == "--speeds") {
      std::size_t at = 0;
      while (at < val.size()) {
        const std::size_t comma = val.find(',', at);
        speeds.push_back(std::atof(val.substr(at, comma - at).c_str()));
        if (comma == std::string::npos) break;
        at = comma + 1;
      }
    } else { std::fprintf(stderr, "unknown option %s\n", key.c_str()); return 2; }
  }
  if (speeds.empty()) speeds = {700.0, 500.0, 300.0, 194.0};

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
    if (!atm || !deorb::loadAtmosphere(atm, planet, error)) {
      std::fprintf(stderr, "no sampled atmosphere: the pressure limits would be heights "
                           "derived from an exponential fit, wrong by kilometres\n");
      return 2;
    }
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

  deorb::terminal::TaemTerminal terminal;
  if (!terminal.configure(vehicle, planet, error)) {
    std::fprintf(stderr, "terminal: %s\n", error.c_str());
    return 2;
  }

  deorb::plan::CaptureZone zone;
  zone.configure(vehicle, planet, terminal.hacGeometry(), runway);
  if (!zone.ready()) { std::fprintf(stderr, "the zone did not configure\n"); return 2; }

  const deorb::Target a = runway.target(0);
  const deorb::Target b = runway.target(1);
  const double lat0 = 0.5 * (a.lat + b.lat);
  const double lon0 = 0.5 * (a.lon + b.lon);
  const double kN = planet.meanRadius;
  const double kE = planet.meanRadius * std::cos(lat0);
  const double half = halfKm * 1000.0;
  const double fromLat = fromLatDeg * kDeg;
  const double fromLon = fromLonDeg * kDeg;

  // The heading at a cell: either the one stated for the whole map, or the
  // bearing there of the great circle from the vehicle, which is what dissolves
  // the circularity between the zone and the heading it depends on.
  const auto headingAt = [&](double lat, double lon) {
    if (!haveFrom) return headingDeg * kDeg;
    return deorb::nav::wrapTwoPi(
        deorb::nav::greatCircleBearing(lat, lon, fromLat, fromLon) + kPi);
  };

  std::printf("{\n");
  std::printf("  \"half_km\": %.1f, \"n\": %d,\n", halfKm, n);
  std::printf("  \"runway\": {\"name\": \"%s\", \"ends\": [[%.1f, %.1f], [%.1f, %.1f]]},\n",
              runway.baseName.c_str(),
              (a.lon - lon0) * kE, (a.lat - lat0) * kN,
              (b.lon - lon0) * kE, (b.lat - lat0) * kN);
  std::printf("  \"heading_mode\": \"%s\",\n", haveFrom ? "per cell, from the vehicle" : "fixed");
  if (!haveFrom) std::printf("  \"heading_deg\": %.1f,\n", headingDeg);

  if (haveFrom) {
    const auto t0 = std::chrono::steady_clock::now();
    const deorb::plan::CaptureAim aim = zone.bestAim(fromLat, fromLon, aimSpeed, half, n);
    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0).count();
    std::printf("  \"aim\": ");
    if (!aim.valid) {
      std::printf("null,\n");
    } else {
      std::printf("{\"lat\": %.6f, \"lon\": %.6f, \"east_km\": %.1f, \"north_km\": %.1f,\n"
                  "    \"heading_deg\": %.2f, \"low\": %.0f, \"high\": %.0f, \"track_km\": %.2f,\n"
                  "    \"turn_deg\": %.1f, \"tangent_km\": %.2f, \"cone_deg\": %.1f,\n"
                  "    \"runway_end\": %d, \"hac_side\": %d, \"turn\": \"%s\"},\n",
                  aim.lat / kDeg, aim.lon / kDeg,
                  deorb::nav::wrapPi(aim.lon - lon0) * kE / 1000.0,
                  (aim.lat - lat0) * kN / 1000.0,
                  aim.heading / kDeg, aim.window.heightLow, aim.window.heightHigh,
                  aim.window.trackLength / 1000.0, aim.window.turnAngle / kDeg,
                  aim.window.tangentLength / 1000.0, aim.window.coneAngle / kDeg,
                  aim.window.runwayEnd, aim.window.hacSide,
                  aim.window.turnDirection > 0 ? "left" : "right");
    }
    std::printf("  \"aim_ms\": %.1f, \"aim_speed\": %.1f,\n", ms, aimSpeed);
    std::printf("  \"from\": {\"lat\": %.6f, \"lon\": %.6f},\n", fromLatDeg, fromLonDeg);
  }

  std::printf("  \"slices\": [\n");
  for (std::size_t s = 0; s < speeds.size(); ++s) {
    const double v = speeds[s];
    double qLow = 0.0, qHigh = 0.0;
    zone.pressureBand(v, qLow, qHigh);
    std::printf("    {\"v\": %.1f, \"r_turn_km\": %.1f, \"q_band\": [%.0f, %.0f],\n",
                v, zone.turnRadius(v) / 1000.0, qLow, qHigh);

    std::printf("     \"lo\": [\n");
    std::vector<std::vector<double>> highs(n, std::vector<double>(n, 0.0));
    for (int row = 0; row < n; ++row) {
      std::printf("      [");
      for (int col = 0; col < n; ++col) {
        const double y = half - 2.0 * half * row / (n - 1);
        const double x = -half + 2.0 * half * col / (n - 1);
        const double lat = lat0 + y / kN;
        const double lon = lon0 + x / kE;
        const deorb::plan::CaptureWindow w = zone.windowAt(lat, lon, headingAt(lat, lon), v);
        if (w.open()) {
          std::printf("%s%.0f", col ? "," : "", w.heightLow);
          highs[row][col] = w.heightHigh;
        } else {
          std::printf("%snull", col ? "," : "");
          highs[row][col] = -1.0;
        }
      }
      std::printf("]%s\n", row + 1 < n ? "," : "");
    }
    std::printf("     ],\n     \"hi\": [\n");
    for (int row = 0; row < n; ++row) {
      std::printf("      [");
      for (int col = 0; col < n; ++col) {
        if (highs[row][col] < 0.0) std::printf("%snull", col ? "," : "");
        else std::printf("%s%.0f", col ? "," : "", highs[row][col]);
      }
      std::printf("]%s\n", row + 1 < n ? "," : "");
    }
    std::printf("     ]}%s\n", s + 1 < speeds.size() ? "," : "");
  }
  std::printf("  ]\n}\n");
  return 0;
}

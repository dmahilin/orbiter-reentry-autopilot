#include "deorb/core/nav/Runway.h"

#include <cmath>
#include <istream>
#include <sstream>
#include <string>

#include "deorb/core/nav/Nav.h"

namespace deorb {
namespace nav {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

std::string trim(const std::string &s) {
  const auto first = s.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) return {};
  const auto last = s.find_last_not_of(" \t\r\n");
  return s.substr(first, last - first + 1);
}

// Base local frame to a position on the planet. See the header for how the
// convention was established.
void localToGeodetic(double baseLat, double baseLon, double planetRadius, double x, double z,
                     double &lat, double &lon) {
  const double north = -x;
  const double east = z;
  const double distance = std::sqrt(north * north + east * east);
  if (distance <= 0.0) {
    lat = baseLat;
    lon = baseLon;
    return;
  }
  const double bearing = std::atan2(east, north);
  destination(baseLat, baseLon, bearing, distance, planetRadius, lat, lon);
}

}  // namespace

Target Runway::target(int index) const {
  Target t;
  if (!valid || index < 0 || index > 1) return t;
  t.lat = end[index].lat;
  t.lon = end[index].lon;
  t.heading = end[index].heading;
  t.elevation = elevation;
  t.length = length;
  t.width = width;
  t.valid = true;
  return t;
}

int Runway::designator(int index) const {
  if (index < 0 || index > 1) return 0;
  double degrees = end[index].heading * 180.0 / kPi;
  degrees = std::fmod(degrees, 360.0);
  if (degrees < 0.0) degrees += 360.0;
  int number = static_cast<int>(std::lround(degrees / 10.0));
  if (number == 0) number = 36;
  return number;
}

bool parseBaseRunways(std::istream &in, double baseLat, double baseLon, double planetRadius,
                      double elevation, std::vector<Runway> &runways, std::string &error) {
  runways.clear();
  error.clear();
  if (planetRadius <= 0.0) {
    error = "planet radius unknown";
    return false;
  }

  std::string line;
  bool inRunway = false;
  bool haveEnd1 = false;
  bool haveEnd2 = false;
  double e1x = 0.0, e1z = 0.0, e2x = 0.0, e2z = 0.0;
  double width = 0.0;
  double ils1 = 0.0, ils2 = 0.0;

  while (std::getline(in, line)) {
    // Base files use ';' for comments, as in "MESH ; Pad 39B".
    const auto semicolon = line.find(';');
    if (semicolon != std::string::npos) line.erase(semicolon);
    const std::string text = trim(line);
    if (text.empty()) continue;

    if (!inRunway) {
      // RUNWAYLIGHTS repeats the same ends and must not be read as a second
      // runway, so match the keyword exactly.
      if (text == "RUNWAY") {
        inRunway = true;
        haveEnd1 = haveEnd2 = false;
        width = ils1 = ils2 = 0.0;
      }
      continue;
    }

    if (text == "END") {
      if (haveEnd1 && haveEnd2) {
        Runway rw;
        rw.elevation = elevation;
        rw.width = width;
        localToGeodetic(baseLat, baseLon, planetRadius, e1x, e1z, rw.end[0].lat, rw.end[0].lon);
        localToGeodetic(baseLat, baseLon, planetRadius, e2x, e2z, rw.end[1].lat, rw.end[1].lon);

        // Landing at one end means flying towards the other.
        rw.end[0].heading =
            greatCircleBearing(rw.end[0].lat, rw.end[0].lon, rw.end[1].lat, rw.end[1].lon);
        rw.end[1].heading =
            greatCircleBearing(rw.end[1].lat, rw.end[1].lon, rw.end[0].lat, rw.end[0].lon);
        if (rw.end[0].heading < 0.0) rw.end[0].heading += kTwoPi;
        if (rw.end[1].heading < 0.0) rw.end[1].heading += kTwoPi;

        rw.length = greatCircleRange(rw.end[0].lat, rw.end[0].lon, rw.end[1].lat, rw.end[1].lon,
                                     planetRadius);
        rw.end[0].ilsFrequency = ils1;
        rw.end[1].ilsFrequency = ils2;
        rw.valid = true;
        runways.push_back(rw);
      }
      inRunway = false;
      continue;
    }

    std::istringstream row(text);
    std::string key;
    row >> key;
    if (key == "END1") {
      double y = 0.0;
      if (row >> e1x >> y >> e1z) haveEnd1 = true;
    } else if (key == "END2") {
      double y = 0.0;
      if (row >> e2x >> y >> e2z) haveEnd2 = true;
    } else if (key == "WIDTH") {
      row >> width;
    } else if (key == "ILS1") {
      row >> ils1;
    } else if (key == "ILS2") {
      row >> ils2;
    }
  }

  if (runways.empty()) {
    error = "no complete RUNWAY block found";
    return false;
  }
  return true;
}

}  // namespace nav
}  // namespace deorb

// Runways, read from Orbiter's own base configuration.
//
// Release principle 5: do not maintain a hardcoded runway list. Orbiter already
// knows where every runway is, in Config/<planet>/Base/<base>.cfg, and a list
// of our own would be wrong the first time somebody installs a scenery add-on.
//
// A runway has two ends and both are usable. Which one to land on is a decision
// the approach selection makes from the wind and the energy available, so the
// data structure carries both rather than resolving one early.
//
// The parser lives here rather than in the adapter because it is text handling
// with no Orbiter in it, which means it can be tested against the real file
// contents without a simulator. Finding which file to open is the adapter's
// job.

#ifndef DEORB_CORE_NAV_RUNWAY_H
#define DEORB_CORE_NAV_RUNWAY_H

#include <iosfwd>
#include <string>
#include <vector>

#include "deorb/core/Types.h"

namespace deorb {
namespace nav {

struct RunwayEnd {
  double lat = 0.0;      // threshold [rad]
  double lon = 0.0;      // [rad]
  double heading = 0.0;  // direction of landing from this threshold [rad]
  double ilsFrequency = 0.0;  // [MHz], zero when the end has no ILS
};

struct Runway {
  RunwayEnd end[2];
  double elevation = 0.0;  // above mean radius [m]
  double length = 0.0;     // [m]
  double width = 0.0;      // [m]
  std::string baseName;
  bool valid = false;

  // A landing target for one end. index 0 lands towards end 1 and vice versa.
  Target target(int index) const;

  // Conventional runway number for an end, 1 to 36, from its landing heading.
  int designator(int index) const;
};

// Parses the RUNWAY blocks of an Orbiter base configuration file.
//
// The base file gives runway ends in a local horizontal frame in metres,
// relative to the base origin given by its Location line. The frame convention
// is not documented in the SDK headers, so it was established by checking four
// known objects in Config/Earth/Base/Canaveral.cfg against their real
// positions: the two runways, and the Launch Complex 39A and 39B meshes. All
// four agree that
//
//     north = -x        east = +z        up = +y
//
// The Shuttle Landing Facility comes out at heading 330 and 5131 m long, and
// the Skid Strip at 310 and 3055 m, which match the real runways 33 and 31.
//
// baseLat and baseLon are the base origin, which the caller gets from Orbiter
// rather than from the Location line, so a base whose file disagrees with the
// simulator follows the simulator.
bool parseBaseRunways(std::istream &in, double baseLat, double baseLon, double planetRadius,
                      double elevation, std::vector<Runway> &runways, std::string &error);

}  // namespace nav
}  // namespace deorb

#endif  // DEORB_CORE_NAV_RUNWAY_H

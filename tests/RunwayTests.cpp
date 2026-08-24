// The runway parser is checked against the real contents of Orbiter's
// Config/Earth/Base/Canaveral.cfg, and against the real world: the Shuttle
// Landing Facility and the Cape Canaveral Skid Strip are runways whose headings
// and lengths are known independently of this project.
//
// That is what makes these tests worth having. A parser test that only checks
// its own fixture proves the code reads what it wrote.

#include <cmath>
#include <sstream>
#include <string>
#include <vector>

#include "TestFramework.h"
#include "deorb/core/nav/Nav.h"
#include "deorb/core/nav/Runway.h"

using namespace deorb;
using namespace deorb::nav;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr double kEarthRadius = 6371000.0;

// Cape Canaveral, from the Location line of the shipped base file. The base
// origin is the Vehicle Assembly Building.
constexpr double kBaseLon = -80.65165 * kDeg;
constexpr double kBaseLat = 28.58438 * kDeg;

// Verbatim from Config/Earth/Base/Canaveral.cfg, including the RUNWAYLIGHTS
// block that repeats the same ends and must not be mistaken for a runway.
const char *kCanaveralExtract = R"(
BASE-V2.0
Name = Cape Canaveral
Location = -80.65165 +28.58438

BEGIN_OBJECTLIST
MESH ; Pad 39A
	FILE KLC39B
	POS -2659 0 4635
END
RUNWAY
	END1 -1150 0 -2880
	END2 -5600 0 -5435
	WIDTH 100
	ILS1 134.2
	ILS2 134.2
	RWTEX Runway2
	NRWSEG 0
END
RUNWAYLIGHTS
	END1 -1150 -5 -2880
	END2 -5600 -5 -5435
	WIDTH 100
	PAPI 20.0 3.0 -2000
END
RUNWAY
	END1 13930 0 9525
	END2 12048 0 7118
	WIDTH 100
	ILS1 132.6
	ILS2 132.6
	RWTEX Runway2
	NRWSEG 0
END
END_OBJECTLIST
)";

std::vector<Runway> parseCanaveral() {
  std::istringstream in(kCanaveralExtract);
  std::vector<Runway> runways;
  std::string error;
  parseBaseRunways(in, kBaseLat, kBaseLon, kEarthRadius, 3.0, runways, error);
  return runways;
}

}  // namespace

TEST(CanaveralHasTwoRunwaysAndTheLightsAreNotOne) {
  const std::vector<Runway> runways = parseCanaveral();
  CHECK(runways.size() == 2);
  for (const Runway &rw : runways) CHECK(rw.valid);
}

TEST(ShuttleLandingFacilityMatchesTheRealRunway) {
  const std::vector<Runway> runways = parseCanaveral();
  CHECK(runways.size() == 2);
  const Runway &slf = runways[0];

  // The real Shuttle Landing Facility is runway 15/33 and 4572 m long. Orbiter
  // models it slightly longer.
  CHECK_NEAR(slf.length, 5131.0, 5.0);
  CHECK_NEAR(slf.end[0].heading / kDeg, 330.1, 0.5);
  CHECK_NEAR(slf.end[1].heading / kDeg, 150.1, 0.5);
  CHECK(slf.designator(0) == 33);
  CHECK(slf.designator(1) == 15);

  // Both ends carry the same ILS in the shipped file.
  CHECK_NEAR(slf.end[0].ilsFrequency, 134.2, 1e-9);
  CHECK_NEAR(slf.end[1].ilsFrequency, 134.2, 1e-9);
  CHECK_NEAR(slf.width, 100.0, 1e-9);
}

TEST(SkidStripMatchesTheRealRunway) {
  const std::vector<Runway> runways = parseCanaveral();
  CHECK(runways.size() == 2);
  const Runway &skid = runways[1];

  // The Cape Canaveral Skid Strip is runway 13/31 and 3048 m long. Getting both
  // of these right from a local coordinate frame that is not documented
  // anywhere is the check that the frame convention is correct.
  CHECK_NEAR(skid.length, 3055.0, 5.0);

  // END1 is the south east threshold, so landing from it flies north west:
  // that end is runway 31 and the other is 13.
  CHECK_NEAR(skid.end[0].heading / kDeg, 308.0, 1.0);
  CHECK(skid.designator(0) == 31);
  CHECK(skid.designator(1) == 13);
}

TEST(RunwayThresholdsSitWhereTheRealOnesDo) {
  const std::vector<Runway> runways = parseCanaveral();
  const Runway &slf = runways[0];

  // The Shuttle Landing Facility runs roughly 28.60 to 28.63 north and just
  // west of 80.66 to 80.71. If the local frame convention were wrong, these
  // would land in the sea or inland by several kilometres.
  for (int i = 0; i < 2; ++i) {
    CHECK(slf.end[i].lat / kDeg > 28.59);
    CHECK(slf.end[i].lat / kDeg < 28.65);
    CHECK(slf.end[i].lon / kDeg < -80.65);
    CHECK(slf.end[i].lon / kDeg > -80.72);
  }

  // The 33 threshold is the southern one, because landing on 33 means flying
  // north west.
  CHECK(slf.end[0].lat < slf.end[1].lat);
}

TEST(EitherEndMakesAUsableTarget) {
  const std::vector<Runway> runways = parseCanaveral();
  const Runway &slf = runways[0];

  for (int i = 0; i < 2; ++i) {
    const Target t = slf.target(i);
    CHECK(t.valid);
    CHECK_NEAR(t.lat, slf.end[i].lat, 1e-12);
    CHECK_NEAR(t.heading, slf.end[i].heading, 1e-12);
    CHECK_NEAR(t.elevation, 3.0, 1e-12);
    CHECK_NEAR(t.length, slf.length, 1e-9);
  }

  // The two ends face opposite ways, which is the whole reason both are kept.
  //
  // Not exactly opposite, though. On a sphere the reciprocal bearing of a great
  // circle differs from 180 degrees by the convergence of the meridians, which
  // over five kilometres at this latitude is about a hundredth of a degree. A
  // tolerance tight enough to reject that would be asserting flat earth.
  const double opposed = std::fabs(nav::wrapPi(slf.end[0].heading - slf.end[1].heading));
  CHECK_NEAR(opposed, kPi, 1.0 * kDeg);
  CHECK(std::fabs(opposed - kPi) > 1e-9);
}

TEST(AFileWithNoRunwayIsAnErrorRatherThanSilence) {
  std::istringstream in("BASE-V2.0\nName = Nowhere\nLocation = 0 0\n");
  std::vector<Runway> runways;
  std::string error;
  CHECK(!parseBaseRunways(in, 0.0, 0.0, kEarthRadius, 0.0, runways, error));
  CHECK(!error.empty());
  CHECK(runways.empty());
}

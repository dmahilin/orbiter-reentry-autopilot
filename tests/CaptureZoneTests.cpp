// The capture zone, pinned to the numbers it was designed against.
//
// Those numbers were produced by the standalone implementations the project
// owner reviewed and approved on 2026-08-30, drawn as maps and as full
// trajectories before any of this was written. They are the specification, so
// they are the test: if the C++ disagrees with them, the C++ is wrong.

#include <cmath>
#include <fstream>
#include <sstream>
#include <string>

#include "TestFramework.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/core/nav/Nav.h"
#include "deorb/core/nav/Runway.h"
#include "deorb/core/plan/CaptureZone.h"
#include "deorb/core/terminal/HacGeometry.h"
#include "deorb/core/terminal/TaemTerminal.h"

using namespace deorb;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

VehicleProfile deltaGlider() {
  VehicleProfile profile;
  std::ifstream in(DEORB_DELTAGLIDER_PROFILE);
  std::string error;
  const bool ok = loadVehicleProfile(in, profile, error);
  CHECK(ok);
  return profile;
}

PlanetModel earth() {
  PlanetModel p;
  p.meanRadius = 6371000.0;
  p.mu = 3.986004418e14;
  p.rotationRate = 7.292115e-5;
  p.surfaceDensity = 1.225;
  p.scaleHeight = 8500.0;
  p.speedOfSoundSL = 340.29;

  // The real atmosphere, sampled from Orbiter itself. The zone's pressure
  // limits are heights, and a height derived from an exponential fit would be
  // wrong by kilometres at the altitudes the window tops out at.
  std::ifstream in(DEORB_EARTH_ATMOSPHERE);
  std::string error;
  const bool ok = loadAtmosphere(in, p, error);
  CHECK(ok);
  return p;
}

// The Shuttle Landing Facility, from the module's own parse of Orbiter's base
// file. Written out here so the geometry test does not depend on finding the
// simulator's configuration.
nav::Runway slf() {
  nav::Runway r;
  r.valid = true;
  r.elevation = 0.0;
  r.length = 5131.0;
  r.width = 91.0;
  r.baseName = "Cape Canaveral";
  r.end[0].lat = 28.59472 * kDeg;
  r.end[0].lon = -80.68115 * kDeg;
  r.end[1].lat = 28.63473 * kDeg;
  r.end[1].lon = -80.70734 * kDeg;
  // Landing from end 0 runs towards end 1 and back again.
  r.end[0].heading = nav::wrapTwoPi(
      nav::greatCircleBearing(r.end[0].lat, r.end[0].lon, r.end[1].lat, r.end[1].lon));
  r.end[1].heading = nav::wrapTwoPi(
      nav::greatCircleBearing(r.end[1].lat, r.end[1].lon, r.end[0].lat, r.end[0].lon));
  return r;
}

terminal::HacGeometry hacFor(const VehicleProfile &profile, const PlanetModel &planet) {
  terminal::TaemTerminal taem;
  std::string error;
  const bool ok = taem.configure(profile, planet, error);
  CHECK(ok);
  return taem.hacGeometry();
}

plan::CaptureZone zone() {
  const VehicleProfile profile = deltaGlider();
  const PlanetModel planet = earth();
  plan::CaptureZone z;
  z.configure(profile, planet, hacFor(profile, planet), slf());
  return z;
}

// A position stated the way the maps state it: kilometres east and north of the
// runway midpoint.
void atOffset(double eastKm, double northKm, double &lat, double &lon) {
  const nav::Runway r = slf();
  const double lat0 = 0.5 * (r.end[0].lat + r.end[1].lat);
  const double lon0 = 0.5 * (r.end[0].lon + r.end[1].lon);
  const double radius = 6371000.0;
  lat = lat0 + northKm * 1000.0 / radius;
  lon = lon0 + eastKm * 1000.0 / (radius * std::cos(lat0));
}

}  // namespace

TEST(TheHacGeometryIsTheOneTheZoneWasDrawnWith) {
  const VehicleProfile profile = deltaGlider();
  const terminal::HacGeometry hac = hacFor(profile, earth());
  CHECK_NEAR(hac.radius, 6049.2, 1.0);
  CHECK_NEAR(hac.finalDistance, 14098.4, 1.0);
  CHECK_NEAR(hac.outerGlideSlope, 20.0 * kDeg, 1e-9);
  CHECK_NEAR(hac.approachSpeed, 180.0, 1e-9);
  CHECK_NEAR(hac.steepAim, 2000.0, 1e-9);
}

TEST(TheTurnRadiusIsTheOneEachSliceWasBuiltAt) {
  const plan::CaptureZone z = zone();
  // v^2 / (g tan 40 deg), the radii the four published slices used.
  CHECK_NEAR(z.turnRadius(700.0), 59500.0, 200.0);
  CHECK_NEAR(z.turnRadius(500.0), 30400.0, 200.0);
  CHECK_NEAR(z.turnRadius(300.0), 10900.0, 200.0);
  CHECK_NEAR(z.turnRadius(194.0), 4600.0, 200.0);
}

TEST(ThePressureBandMatchesTheMeasuredLimits) {
  const plan::CaptureZone z = zone();

  // At 700 m/s the controllability floor of 3600 Pa is what caps the zone from
  // above, at 31.5 km, and the structural ceiling of 300 kPa sits just off the
  // ground - at sea level the vehicle at this speed is at 300.06 kPa, which is
  // its own damage limit and the reason the zone reaches the surface at all.
  double lo = 0.0, hi = 0.0;
  z.pressureBand(700.0, lo, hi);
  CHECK_NEAR(lo, 2.0, 60.0);
  CHECK_NEAR(hi, 31470.0, 60.0);

  z.pressureBand(500.0, lo, hi);
  CHECK_NEAR(lo, 0.0, 60.0);
  CHECK_NEAR(hi, 27109.0, 60.0);

  z.pressureBand(300.0, lo, hi);
  CHECK_NEAR(hi, 20656.0, 60.0);

  z.pressureBand(194.0, lo, hi);
  CHECK_NEAR(hi, 15112.0, 60.0);
}

TEST(OneFittingPathMatchesTheDrawnGeometry) {
  const plan::CaptureZone z = zone();

  // The case drawn for the owner: 120 km west and 60 km south of the runway,
  // heading 070, at the handover speed. Turning left onto the far tangent.
  double lat = 0.0, lon = 0.0;
  atOffset(-120.0, -60.0, lat, lon);
  const plan::CaptureWindow w = z.windowAt(lat, lon, 70.0 * kDeg, 700.0);

  CHECK(w.pathExists);
  CHECK_NEAR(w.turnAngle / kDeg, 17.9, 0.4);
  CHECK_NEAR(w.turnAngle * z.turnRadius(700.0) / 1000.0, 18.5, 0.5);
  CHECK_NEAR(w.tangentLength / 1000.0, 109.6, 1.2);
  CHECK_NEAR(w.coneAngle / kDeg, 98.0, 1.5);
  CHECK_NEAR(w.trackLength / 1000.0, 152.6, 1.6);
  CHECK(w.turnDirection > 0);  // left
  CHECK(w.hacSide > 0);
  CHECK(w.runwayEnd == 1);

  // And the second one, further out on the same heading.
  atOffset(-152.0, -71.0, lat, lon);
  const plan::CaptureWindow w2 = z.windowAt(lat, lon, 70.0 * kDeg, 700.0);
  CHECK(w2.pathExists);
  CHECK_NEAR(w2.turnAngle / kDeg, 13.5, 0.4);
  CHECK_NEAR(w2.tangentLength / 1000.0, 147.0, 1.5);
  CHECK_NEAR(w2.coneAngle / kDeg, 93.6, 1.5);
  CHECK_NEAR(w2.trackLength / 1000.0, 185.1, 1.9);
}

TEST(TheWindowAtTheAimCellMatchesTheDrawnNumbers) {
  const plan::CaptureZone z = zone();

  // The cell the first aim search settled on, with the heading the great circle
  // from the vehicle makes there: 51 km west and 102 km north, heading 112.5.
  double lat = 0.0, lon = 0.0;
  atOffset(-51.0, 102.0, lat, lon);
  const plan::CaptureWindow w = z.windowAt(lat, lon, 112.5 * kDeg, 700.0);

  CHECK(w.open());
  CHECK_NEAR(w.trackLength / 1000.0, 117.3, 1.2);
  CHECK_NEAR(w.heightLow, 5851.0, 120.0);
  CHECK_NEAR(w.heightHigh, 31469.0, 120.0);
}

TEST(TheZoneReachesAsFarAsEachSliceSaidItDid) {
  const plan::CaptureZone z = zone();

  // The published extent along the runway row, heading 070: the zone opens some
  // way out from the threshold and shuts again where the energy needed exceeds
  // what the pressure floor allows the vehicle to carry.
  struct Case {
    double speed;
    double innerKm;
    double outerKm;
  };
  const Case cases[] = {{700.0, 21.0, 210.0}, {500.0, 15.0, 144.0},
                        {300.0, 0.0, 84.0},   {194.0, 0.0, 51.0}};

  for (const Case &c : cases) {
    double inner = 1e9, outer = -1e9;
    for (int i = -450; i <= 450; ++i) {
      double lat = 0.0, lon = 0.0;
      atOffset(static_cast<double>(i) * 3.0, 0.0, lat, lon);
      if (!z.windowAt(lat, lon, 70.0 * kDeg, c.speed).open()) continue;
      const double d = std::fabs(static_cast<double>(i) * 3.0);
      inner = std::min(inner, d);
      outer = std::max(outer, d);
    }
    CHECK_NEAR(inner, c.innerKm, 4.0);
    CHECK_NEAR(outer, c.outerKm, 5.0);
  }
}

TEST(MembershipIsAboutTheStateAndNothingElse) {
  const plan::CaptureZone z = zone();

  double lat = 0.0, lon = 0.0;
  atOffset(-51.0, 102.0, lat, lon);
  const double heading = 112.5 * kDeg;

  // Inside the window, and outside it above and below, on the same ground.
  CHECK(z.contains(lat, lon, heading, 700.0, 20000.0));
  CHECK(!z.contains(lat, lon, heading, 700.0, 35000.0));
  CHECK(!z.contains(lat, lon, heading, 700.0, 2000.0));

  // The heading is part of the state: pointing away from the runway costs the
  // turn, and at this speed the turn radius is 59.5 km.
  const plan::CaptureWindow towards = z.windowAt(lat, lon, heading, 700.0);
  const plan::CaptureWindow away = z.windowAt(lat, lon, nav::wrapTwoPi(heading + kPi), 700.0);
  CHECK(away.trackLength > towards.trackLength);

  // Far enough out, nothing is in the zone at any height.
  atOffset(-400.0, 0.0, lat, lon);
  CHECK(!z.windowAt(lat, lon, 90.0 * kDeg, 700.0).open());
}

TEST(TheAimIsTheNearestOfTheWidestWindows) {
  const plan::CaptureZone z = zone();

  // The real recorded state: the failed deorbit as it passed 100 km, over the
  // Pacific, ten thousand kilometres of great circle from the Cape.
  const double vehicleLat = 18.182409 * kDeg;
  const double vehicleLon = 175.185710 * kDeg;

  const plan::CaptureAim aim = z.bestAim(vehicleLat, vehicleLon, 700.0, 450000.0, 301);
  CHECK(aim.valid);

  // West and a little north of the runway, on the approach side, with the
  // window as wide as the pressure floor allows. The bare widest cell sits on a
  // 150 km ridge of equally wide windows and is chosen by scan order; this rule
  // takes the nearest of them, which is stable.
  const nav::Runway r = slf();
  const double lat0 = 0.5 * (r.end[0].lat + r.end[1].lat);
  const double lon0 = 0.5 * (r.end[0].lon + r.end[1].lon);
  const double east = nav::wrapPi(aim.lon - lon0) * 6371000.0 * std::cos(lat0) / 1000.0;
  const double north = (aim.lat - lat0) * 6371000.0 / 1000.0;
  CHECK_NEAR(east, -105.0, 12.0);
  CHECK_NEAR(north, 51.0, 12.0);
  CHECK_NEAR(aim.heading / kDeg, 112.2, 1.0);
  CHECK_NEAR(aim.window.trackLength / 1000.0, 117.8, 4.0);
  CHECK_NEAR(aim.window.heightHigh, 31470.0, 200.0);
  CHECK(aim.window.width() > 25000.0);

  // The aim is in the zone by construction, which is the whole point of it.
  CHECK(z.contains(aim.lat, aim.lon, aim.heading,
                   700.0, 0.5 * (aim.window.heightLow + aim.window.heightHigh)));
}

TEST(AZoneWithoutARunwayAnswersNothing) {
  plan::CaptureZone z;
  CHECK(!z.ready());
  CHECK(!z.windowAt(0.0, 0.0, 0.0, 700.0).open());
  CHECK(!z.contains(0.0, 0.0, 0.0, 700.0, 10000.0));
  CHECK(!z.bestAim(0.0, 0.0, 700.0).valid);
}

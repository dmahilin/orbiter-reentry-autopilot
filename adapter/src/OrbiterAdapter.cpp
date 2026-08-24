#include "deorb/adapter/OrbiterAdapter.h"

#include <windows.h>

#include <algorithm>
#include <cmath>

#include "Orbitersdk.h"
#include "deorb/core/nav/Nav.h"

namespace deorb {
namespace adapter {

namespace {

constexpr double kTwoPi = 6.28318530717958647692;

// Orbiter's local horizon frame, documented at VESSEL::GetAirspeedVector:
// x = longitudinal (east), y = vertical (up), z = latitudinal (north).
Vec3 horizonToPlanetFixed(double lat, double lon, const VECTOR3 &h) {
  const double cl = std::cos(lat);
  const double sl = std::sin(lat);
  const double co = std::cos(lon);
  const double so = std::sin(lon);
  const Vec3 up{cl * co, cl * so, sl};
  const Vec3 east{-so, co, 0.0};
  const Vec3 north = cross(up, east);
  return east * h.x + up * h.y + north * h.z;
}

}  // namespace

bool readPlanetModel(OBJHANDLE hPlanet, PlanetModel &planet) {
  if (!hPlanet) return false;
  if (oapiGetObjectType(hPlanet) != OBJTP_PLANET) return false;

  planet = PlanetModel{};
  planet.meanRadius = oapiGetSize(hPlanet);
  planet.mu = GGRAV * oapiGetMass(hPlanet);

  const double period = oapiGetPlanetPeriod(hPlanet);
  planet.rotationRate = period != 0.0 ? kTwoPi / period : 0.0;

  // The exponential atmosphere is only used by the 3-DOF model and by guidance
  // predictions. Inside Orbiter the true density is measured every step, so a
  // planet without atmosphere data is still usable.
  if (oapiPlanetHasAtmosphere(hPlanet)) {
    const ATMCONST *atm = oapiGetPlanetAtmConstants(hPlanet);
    if (atm) {
      ATMPARAM prm;
      oapiGetPlanetAtmParams(hPlanet, planet.meanRadius, &prm);
      planet.surfaceDensity = prm.rho;
      // Scale height from the ideal gas law at the surface, using the planet's
      // own gas constant and gravity rather than a tabulated figure.
      const double g0 = planet.meanRadius > 0.0
                            ? planet.mu / (planet.meanRadius * planet.meanRadius)
                            : 0.0;
      if (g0 > 0.0 && prm.rho > 0.0) planet.scaleHeight = prm.p / (prm.rho * g0);
      if (prm.T > 0.0) planet.speedOfSoundSL = std::sqrt(atm->gamma * atm->R * prm.T);
    }
  }

  return planet.meanRadius > 0.0 && planet.mu > 0.0;
}

bool readVehicleState(const VESSEL *vessel, const PlanetModel &planet, double simt,
                      VehicleState &state) {
  if (!vessel || planet.meanRadius <= 0.0) return false;

  // The const_cast is unavoidable: the Orbiter accessors are non-const members
  // even though they only read.
  VESSEL *v = const_cast<VESSEL *>(vessel);

  // GetEquPos returns the reference body handle, not a status flag; NULL means
  // no reference body is available.
  double lon = 0.0, lat = 0.0, radius = 0.0;
  if (v->GetEquPos(lon, lat, radius) == nullptr) return false;

  state = VehicleState{};
  state.time = simt;
  state.lat = lat;
  state.lon = lon;
  state.radius = radius;
  state.altitude = v->GetAltitude();
  state.mass = v->GetMass();
  state.position = nav::sphericalToCartesian(lat, lon, radius);

  // Orbiter keeps the two velocities apart already, so no wind model is needed
  // to separate them here: the difference between these two vectors IS the wind
  // the simulator is applying.
  VECTOR3 groundHorizon{0.0, 0.0, 0.0};
  v->GetGroundspeedVector(FRAME_HORIZON, groundHorizon);
  state.groundVelocity = horizonToPlanetFixed(lat, lon, groundHorizon);
  nav::velocityToFlightPath(lat, lon, state.groundVelocity, state.groundSpeed, state.fpa,
                            state.heading);

  VECTOR3 airHorizon{0.0, 0.0, 0.0};
  if (!v->GetAirspeedVector(FRAME_HORIZON, airHorizon)) {
    // Outside an atmosphere Orbiter returns the ground speed vector instead.
    airHorizon = groundHorizon;
  }
  state.airVelocity = horizonToPlanetFixed(lat, lon, airHorizon);
  state.airspeed = norm(state.airVelocity);

  state.density = v->GetAtmDensity();
  state.dynPressure = v->GetDynPressure();
  state.mach = v->GetMachNumber();
  state.aoa = v->GetAOA();
  state.bank = v->GetBank();

  // Drag and lift as accelerations. Orbiter reports the magnitudes of the
  // aerodynamic forces the vessel is actually experiencing, which is what
  // drag-profile guidance closes the loop on.
  if (state.mass > 0.0) {
    state.dragAccel = v->GetDrag() / state.mass;
    state.liftAccel = v->GetLift() / state.mass;
  }

  state.onGround = v->GetFlightStatus() & 1;
  return true;
}

bool findNearestBase(OBJHANDLE hPlanet, double lat, double lon, Target &target,
                     std::string &name) {
  target = Target{};
  name.clear();
  if (!hPlanet) return false;

  const DWORD count = oapiGetBaseCount(hPlanet);
  if (count == 0) return false;

  const double radius = oapiGetSize(hPlanet);
  double bestRange = -1.0;
  OBJHANDLE best = nullptr;
  double bestLat = 0.0, bestLon = 0.0;

  for (DWORD i = 0; i < count; ++i) {
    OBJHANDLE hBase = oapiGetBaseByIndex(hPlanet, static_cast<int>(i));
    if (!hBase) continue;
    double baseLon = 0.0, baseLat = 0.0;
    oapiGetBaseEquPos(hBase, &baseLon, &baseLat);
    const double range = nav::greatCircleRange(lat, lon, baseLat, baseLon, radius);
    if (bestRange < 0.0 || range < bestRange) {
      bestRange = range;
      best = hBase;
      bestLat = baseLat;
      bestLon = baseLon;
    }
  }

  if (!best) return false;

  char buffer[128] = {0};
  oapiGetObjectName(best, buffer, sizeof(buffer) - 1);
  name = buffer;

  target.lat = bestLat;
  target.lon = bestLon;
  target.elevation = 0.0;  // runway elevation needs the base configuration file
  target.valid = true;
  return true;
}

}  // namespace adapter
}  // namespace deorb

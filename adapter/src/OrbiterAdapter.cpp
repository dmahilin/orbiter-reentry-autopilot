#include "deorb/adapter/OrbiterAdapter.h"

#include <windows.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <cstdlib>
#include <cstdio>
#include <fstream>

#include "Orbitersdk.h"
#include "deorb/adapter/Install.h"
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

      // And the real thing, sampled from the same function Orbiter uses to fly
      // the vehicle. Not a fit and not a model: the values themselves.
      //
      // The exponential above is a SEA LEVEL statement and is wrong by a factor
      // of three at fifty kilometres and twenty at a hundred, measured against
      // 76970 recorded samples. Inside Orbiter that never mattered, because
      // Orbiter computes the forces; it mattered enormously in the 3-DOF model,
      // which had nothing else to fly in, and it is why the harness and the
      // simulator disagreed about the whole entry.
      //
      // A kilometre to eighty and two above it: the interesting structure is the
      // stratopause and the mesosphere, and above eighty there is little enough
      // air that the interpolation error is smaller than the force it produces.
      planet.densityAltitude.clear();
      planet.densityValue.clear();
      for (double h = 0.0; h <= 200000.0; h += (h < 80000.0 ? 1000.0 : 2000.0)) {
        ATMPARAM at;
        oapiGetPlanetAtmParams(hPlanet, planet.meanRadius + h, &at);
        if (!(at.rho > 0.0)) break;   // above the atmosphere, and the edge holds
        planet.densityAltitude.push_back(h);
        planet.densityValue.push_back(at.rho);
      }
      oapiWriteLogV("DeorbMFD: atmosphere sampled, %d points, rho %.4g at 0 m, %.4g at %.0f km",
                    static_cast<int>(planet.densityValue.size()),
                    planet.densityValue.empty() ? 0.0 : planet.densityValue.front(),
                    planet.densityValue.empty() ? 0.0 : planet.densityValue.back(),
                    planet.densityAltitude.empty() ? 0.0
                                                   : planet.densityAltitude.back() / 1000.0);

      // Written out on request so the 3-DOF model can fly the same air without
      // Orbiter present. One file, generated, never hand-edited.
      const char *dump = std::getenv("DEORB_ATMDUMP");
      if (dump && dump[0] != '0' && !planet.densityValue.empty()) {
        const std::string path = orbiterRoot() + "\\deorb_atmosphere.txt";
        if (std::FILE *f = std::fopen(path.c_str(), "w")) {
          std::fprintf(f, "# Orbiter's own atmosphere, sampled with "
                          "oapiGetPlanetAtmParams.\n"
                          "# altitude_m  density_kg_m3\n");
          for (std::size_t i = 0; i < planet.densityValue.size(); ++i) {
            std::fprintf(f, "%9.0f %14.7e\n", planet.densityAltitude[i],
                         planet.densityValue[i]);
          }
          std::fclose(f);
          oapiWriteLogV("DeorbMFD: atmosphere written to %s", path.c_str());
        }
      }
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

  // Thrust acceleration for the burn ledger.
  //
  // Honestly labelled: this is the COMMANDED level times each thruster's vacuum
  // maximum, not a measurement. VesselAPI.h documents GetThrusterMax0 as "the
  // maximum vacuum thrust rating" and notes that the rating in the presence of
  // atmospheric ambient pressure is a different number. In vacuum, where the
  // deorbit burn happens, the two agree and the ledger is right; the comment
  // that used to be here claimed the burn integrates what the engine delivered
  // rather than what it was asked for, and that is exactly what it does not do.
  //
  // It matters because the ledger is the only thing that decides when the burn
  // stops. An engine that under-delivers would be invisible to it.
  {
    THGROUP_HANDLE group = v->GetThrusterGroupHandle(THGROUP_MAIN);
    double thrust = 0.0;
    if (group) {
      const DWORD count = v->GetGroupThrusterCount(group);
      for (DWORD i = 0; i < count; ++i) {
        THRUSTER_HANDLE th = v->GetGroupThruster(group, i);
        if (th) thrust += v->GetThrusterMax0(th) * v->GetThrusterLevel(th);
      }
    }
    state.thrustAccel = state.mass > 0.0 ? thrust / state.mass : 0.0;
  }
  state.bank = v->GetBank();

  // Drag and lift as accelerations. Orbiter reports the magnitudes of the
  // aerodynamic forces the vessel is actually experiencing, which is what
  // drag-profile guidance closes the loop on.
  if (state.mass > 0.0) {
    state.dragAccel = v->GetDrag() / state.mass;
    state.liftAccel = v->GetLift() / state.mass;
  }

  // GroundContact, not the flight status bit.
  //
  // VesselAPI.h documents bit 0 of GetFlightStatus as "vessel is inactive
  // (landed)", which is the parked state, not the rolling one: a vehicle that
  // has just touched down and is doing a hundred and fifty metres per second
  // down the runway is still active by that flag, and reads as airborne. So
  // the rollout never began, the wheel brakes were never commanded, and the
  // attitude loop went on flying a vehicle that was on its wheels, firing
  // reaction jets against the runway.
  //
  // GroundContact is the flag that means what this needs: "at least one of the
  // vessel's touchdown reference points is in contact with a planet surface".
  state.onGround = v->GroundContact();
  return true;
}

MainEngine surveyMainEngine(const VESSEL *vessel) {
  MainEngine out;
  if (!vessel) return out;
  VESSEL *v = const_cast<VESSEL *>(vessel);

  THGROUP_HANDLE group = v->GetThrusterGroupHandle(THGROUP_MAIN);
  if (!group) return out;

  const DWORD count = v->GetGroupThrusterCount(group);
  if (count == 0) return out;

  PROPELLANT_HANDLE tank = nullptr;
  double ispSum = 0.0;
  for (DWORD i = 0; i < count; ++i) {
    THRUSTER_HANDLE th = v->GetGroupThruster(group, i);
    if (!th) continue;
    out.maxThrust += v->GetThrusterMax0(th);
    ispSum += v->GetThrusterIsp0(th);
    if (!tank) tank = v->GetThrusterResource(th);
  }
  out.exhaustVelocity = count > 0 ? ispSum / count : 0.0;
  if (tank) out.propellant = v->GetPropellantMass(tank);

  const double mass = v->GetMass();
  if (mass > 0.0) out.acceleration = out.maxThrust / mass;

  // Tsiolkovsky, on the propellant this engine can actually reach. Orbiter's
  // Isp is already an exhaust velocity in metres per second, so no standard
  // gravity appears and none has to be assumed.
  if (out.exhaustVelocity > 0.0 && mass > out.propellant && out.propellant > 0.0) {
    out.deltaV = out.exhaustVelocity * std::log(mass / (mass - out.propellant));
  }
  return out;
}

double dumpMainPropellant(VESSEL *vessel, double maxEntryMass, double reserve) {
  // Propellant that has already done its work is not fuel, it is ballast, and
  // an entry pays for ballast at one for one.
  //
  // Every limit that ends an entry badly scales with mass. The dynamic pressure
  // a quasi-equilibrium glide has to fly at is m (g - V^2/r) over S Cl, so a
  // vehicle a quarter too heavy has to glide a quarter deeper into the
  // atmosphere, where the pitch effectors may no longer hold the attitude the
  // thermal schedule requires. On 2026-08-25 that is exactly what happened: the
  // glider entered at 21 tonnes against a limit near 17, lost the nose at Mach
  // 11, flew the rest of the entry trimmed flat at a third of the reference
  // drag, and arrived at the terminal interface with 49 km of surplus energy
  // height that nothing could absorb. Nine of those tonnes were main propellant
  // that no part of the flight had any use for: the deorbit burn itself costs
  // 57 kg at this vessel's exhaust velocity.
  //
  // Orbiter has no fuel dump for this vessel - there is none in its source -
  // but the SDK sanctions doing it from a module. VesselAPI.h:2243-2256 says
  // SetPropellantMass "should be used to simulate refuelling, fuel leaks,
  // cross-feeding between tanks", and a controlled dump is a deliberate leak.
  //
  // Only as much as necessary, and never below what a pending burn still needs.
  // A vehicle already inside its limit is left alone: throwing away propellant
  // the flight does not need to throw away would be a surprise, and surprising
  // the pilot is its own kind of failure.
  if (!vessel || maxEntryMass <= 0.0) return 0.0;

  const double mass = vessel->GetMass();
  const double excess = mass - maxEntryMass;
  if (excess <= 0.0) return 0.0;

  // The tank the main engine draws from, found through the engine rather than
  // by index, because the index is a property of how the vessel happened to
  // create its resources and the module has no business knowing it.
  THGROUP_HANDLE group = vessel->GetThrusterGroupHandle(THGROUP_MAIN);
  if (!group || vessel->GetGroupThrusterCount(group) == 0) return 0.0;
  THRUSTER_HANDLE th = vessel->GetGroupThruster(group, 0);
  if (!th) return 0.0;
  PROPELLANT_HANDLE tank = vessel->GetThrusterResource(th);
  if (!tank) return 0.0;

  const double aboard = vessel->GetPropellantMass(tank);
  const double dumpable = std::max(aboard - std::max(reserve, 0.0), 0.0);
  const double dumped = std::min(excess, dumpable);
  if (dumped <= 0.0) return 0.0;

  vessel->SetPropellantMass(tank, aboard - dumped);
  return dumped;
}

namespace {

// The configuration file for a base, found by what is inside it rather than by
// what it is called.
//
// Orbiter reports the base object as "Cape Canaveral" while its file is
// Canaveral.cfg, so building the path from the object name finds nothing and
// the base is silently skipped. That is how the vehicle ended up aimed at
// Edwards, two thousand kilometres from the runway it was sent to. Every base
// file states its own name on a Name line, so the directory is read once and
// the two are matched on that.
std::string baseConfigPath(const std::string &planet, const std::string &baseName) {
  const std::string directory = orbiterRoot() + "\\Config\\" + planet + "\\Base";

  // The obvious path first, because for most bases the file really is named
  // after the object and there is no reason to read a directory to find out.
  const std::string direct = directory + "\\" + baseName + ".cfg";
  {
    std::ifstream probe(direct.c_str());
    if (probe) return direct;
  }

  WIN32_FIND_DATAA find = {};
  const std::string pattern = directory + "\\*.cfg";
  HANDLE handle = FindFirstFileA(pattern.c_str(), &find);
  if (handle == INVALID_HANDLE_VALUE) return std::string();

  std::string answer;
  do {
    const std::string path = directory + "\\" + find.cFileName;
    std::ifstream in(path.c_str());
    if (!in) continue;

    std::string line;
    while (std::getline(in, line)) {
      // Only the header is worth reading. A base file is thousands of lines of
      // meshes and the name is in the first few.
      const std::string::size_type equals = line.find('=');
      if (equals == std::string::npos) continue;
      std::string key = line.substr(0, equals);
      std::string value = line.substr(equals + 1);
      const auto trim = [](std::string &t) {
        const auto first = t.find_first_not_of(" \t\r\n");
        const auto last = t.find_last_not_of(" \t\r\n");
        t = first == std::string::npos ? std::string() : t.substr(first, last - first + 1);
      };
      trim(key);
      trim(value);
      if (key == "Name" || key == "NAME") {
        if (value == baseName) answer = path;
        break;
      }
    }
    if (!answer.empty()) break;
  } while (FindNextFileA(handle, &find));

  FindClose(handle);
  return answer;
}

}  // namespace

bool listLandingSites(OBJHANDLE hPlanet, double lat, double lon,
                      std::vector<LandingSite> &sites, std::string &error) {
  sites.clear();
  error.clear();
  if (!hPlanet) {
    error = "no planet";
    return false;
  }

  const DWORD count = oapiGetBaseCount(hPlanet);
  if (count == 0) {
    error = "planet has no bases";
    return false;
  }

  char planetName[128] = {0};
  oapiGetObjectName(hPlanet, planetName, sizeof(planetName) - 1);
  const double radius = oapiGetSize(hPlanet);

  std::string firstError;
  for (DWORD i = 0; i < count; ++i) {
    OBJHANDLE hBase = oapiGetBaseByIndex(hPlanet, static_cast<int>(i));
    if (!hBase) continue;

    LandingSite site;
    char buffer[128] = {0};
    oapiGetObjectName(hBase, buffer, sizeof(buffer) - 1);
    site.name = buffer;
    oapiGetBaseEquPos(hBase, &site.lon, &site.lat);
    site.range = nav::greatCircleRange(lat, lon, site.lat, site.lon, radius);

    const std::string path = baseConfigPath(planetName, site.name);
    std::ifstream in(path.c_str());
    if (path.empty() || !in) {
      if (firstError.empty()) firstError = "no configuration file for " + site.name;
      continue;
    }

    const double elevation = oapiSurfaceElevation(hPlanet, site.lon, site.lat);
    std::string parseError;
    if (!nav::parseBaseRunways(in, site.lat, site.lon, radius, elevation, site.runways,
                               parseError) ||
        site.runways.empty()) {
      // Not a landing site. Left out silently rather than reported, because a
      // base with no runway is the normal case and not a fault.
      if (firstError.empty()) firstError = site.name + ": " + parseError;
      continue;
    }

    sites.push_back(std::move(site));
  }

  std::sort(sites.begin(), sites.end(),
            [](const LandingSite &a, const LandingSite &b) { return a.range < b.range; });

  if (sites.empty()) {
    error = firstError.empty() ? "no base with a runway" : firstError;
    return false;
  }
  return true;
}

bool findLandingSite(OBJHANDLE hPlanet, double lat, double lon, const std::string &preferred,
                     std::vector<nav::Runway> &runways, std::string &name,
                     std::string &error) {
  runways.clear();
  name.clear();
  error.clear();
  if (!hPlanet) {
    error = "no planet";
    return false;
  }

  const DWORD count = oapiGetBaseCount(hPlanet);
  if (count == 0) {
    error = "planet has no bases";
    return false;
  }

  char planetName[128] = {0};
  oapiGetObjectName(hPlanet, planetName, sizeof(planetName) - 1);
  const double radius = oapiGetSize(hPlanet);

  // Every base, ordered by how good a candidate it is: the preferred one first,
  // then the rest by distance. Ordering rather than picking is the point. A
  // base is only a landing site if it has a runway, and whether it does cannot
  // be known until its configuration has been read, so the choice has to be
  // able to move on rather than commit to its first guess.
  struct Candidate {
    std::string name;
    double lat = 0.0;
    double lon = 0.0;
    double range = 0.0;
    bool preferred = false;
  };
  std::vector<Candidate> candidates;
  candidates.reserve(count);

  for (DWORD i = 0; i < count; ++i) {
    OBJHANDLE hBase = oapiGetBaseByIndex(hPlanet, static_cast<int>(i));
    if (!hBase) continue;

    Candidate c;
    char buffer[128] = {0};
    oapiGetObjectName(hBase, buffer, sizeof(buffer) - 1);
    c.name = buffer;
    oapiGetBaseEquPos(hBase, &c.lon, &c.lat);
    c.range = nav::greatCircleRange(lat, lon, c.lat, c.lon, radius);

    // Matched as a substring, not for equality. The base is named "Cape
    // Canaveral" while its configuration file is Canaveral.cfg, and taking the
    // file name for the object name is what put the vehicle on approach to
    // Vandenberg, four thousand kilometres from where it was aimed.
    c.preferred = !preferred.empty() && c.name.find(preferred) != std::string::npos;
    candidates.push_back(c);
  }

  if (candidates.empty()) {
    error = "no base found";
    return false;
  }

  std::sort(candidates.begin(), candidates.end(), [](const Candidate &a, const Candidate &b) {
    if (a.preferred != b.preferred) return a.preferred;
    return a.range < b.range;
  });

  std::string firstError;
  for (const Candidate &c : candidates) {
    const std::string path = baseConfigPath(planetName, c.name);
    std::ifstream in(path.c_str());
    if (path.empty() || !in) {
      if (firstError.empty()) firstError = "no configuration file for " + c.name;
      continue;
    }

    const double elevation = oapiSurfaceElevation(hPlanet, c.lon, c.lat);
    std::vector<nav::Runway> found;
    std::string parseError;
    if (!nav::parseBaseRunways(in, c.lat, c.lon, radius, elevation, found, parseError) ||
        found.empty()) {
      // A base without a runway is not a landing site. Vandenberg is one:
      // Orbiter gives it pads and no runway at all.
      if (firstError.empty()) firstError = c.name + ": " + parseError;
      continue;
    }

    // The name is published only now, together with a runway that was actually
    // read. Setting it earlier made the display contradict itself: it showed a
    // target while the autopilot reported having none.
    runways = found;
    name = c.name;
    return true;
  }

  error = firstError.empty() ? "no base with a runway" : firstError;
  return false;
}

// findNearestBase was removed on 2026-08-27. It had no callers anywhere in the
// project, and it hardcoded target.elevation = 0.0 with a comment saying the
// runway elevation needed the base configuration file - which findLandingSite,
// the function that is actually used, has been reading through
// oapiSurfaceElevation all along. A dead fallback stating a wrong value for a
// quantity the live code gets right is worse than no fallback: it was read as
// evidence of a flight defect that does not exist.

}  // namespace adapter
}  // namespace deorb

#include "deorb/adapter/System.h"

#include <windows.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <memory>

#include "Orbitersdk.h"
#include "deorb/adapter/Install.h"
#include "deorb/adapter/OrbiterAdapter.h"
#include "deorb/core/guidance/DragProfileGuidance.h"
#include "deorb/core/terminal/TaemTerminal.h"

namespace deorb {
namespace adapter {

namespace {

// The default landing site for version one. The scope is one site, selectable
// but not required to be configured, and this is the one the shipped scenario
// aims at. A base of this name that the planet does not have falls back to the
// nearest, which is what an unfamiliar planet would want anyway.
const char *const kDefaultSite = "Cape Canaveral";

// Unattended runs, and the time acceleration they need to finish.
//
// A deorbit from 400 km is about fifty minutes of simulated time. At real time
// a batch run of a dozen dispersion cases is half a day, which is another way of
// saying the harness does not exist. DEORB_TIMEWARP names the largest
// acceleration an unattended run may use; unset, nothing here does anything and
// nothing here does anything.
//
// The schedule is not one number, because the parts of the flight do not
// tolerate the same acceleration. Orbiter integrates with a step that grows with
// the warp factor, so warp is only free where the state is changing slowly.
//
//   vacuum coast   the whole requested factor. Nothing is happening but Kepler,
//                  and Kepler integrates exactly.
//   the burn       none. Thrust integrated over a coarse step puts the vehicle
//                  on a different orbit from the one the solver planned, and the
//                  burn is the one place in the flight where that is not
//                  recoverable.
//   upper entry    ten. The pilot flew this scenario by hand at ten on
//                  2026-08-27 and the flight was good, so ten is a MEASURED
//                  ceiling for this phase rather than a chosen one.
//   below 20 km    none. Everything the terminal phase regulates - the glide
//                  slope, the flare, the touchdown - has time constants of
//                  seconds, and the flare is decided in the last thirty metres.
//
// CANDIDATE. Every entry above except the ten is a judgement, and a batch result
// that differs from a real time run is evidence against this table, not against
// the guidance.
double batchTimeWarp(bool headless, const VehicleState &state, const Command &command,
                     double heightAboveRunway, double burnCountdown, bool burnAhead) {
  // Never in a session anybody is flying.
  //
  // The environment variable was supposed to be enough and was not. It was left
  // set from an earlier batch run and took the time controls away from a hand
  // flown Habana deorbit for the whole flight, while the comment above claimed
  // a hand flown session was untouched. A variable says what somebody once
  // intended; the render mode says whether there is a person in the room.
  if (!headless) return 0.0;

  const char *requested = std::getenv("DEORB_TIMEWARP");
  if (!requested || requested[0] == '\0' || requested[0] == '0') return 0.0;
  const double ceiling = std::atof(requested);
  if (!(ceiling > 1.0)) return 0.0;

  // Out of warp BEFORE ignition, not when the throttle appears.
  //
  // Reacting to the throttle is one step too late, and one step at a hundred is
  // a second and a half against a burn of five. Measured on the first run of
  // this facility, 2026-08-27: the acceleration dropped from a hundred to one
  // only once the engine was already lit. The impulse still came out right, to
  // a tenth of a metre per second, because the burn is flown to accumulated
  // delta-v rather than to a clock - but the attitude and the position it was
  // applied at were integrated at the coarse step, and neither of those is
  // self-correcting.
  //
  // The lead covers the slew as well as the burn. The vehicle turns a hundred
  // and eighty degrees onto retrograde first, on reaction jets, in vacuum, with
  // nothing to damp it. That is the part of the flight a coarse step damages
  // most and the part that has no aerodynamic authority to recover with.
  if (burnAhead && burnCountdown < 120.0) return 1.0;
  if (command.throttle > 0.0) return 1.0;

  // On the ground, never. A vehicle stopped on the runway has zero airspeed and
  // therefore zero dynamic pressure, which the vacuum arm below reads as an
  // orbital coast: the first run of this facility landed, stopped, and then ran
  // on at a hundred for twenty-nine thousand seconds of simulated time, filling
  // the recording with a stationary vehicle. The test is the wheels, not the
  // air.
  if (state.onGround || heightAboveRunway < 100.0) return 1.0;

  if (state.dynPressure < 1.0) return ceiling;
  if (heightAboveRunway > 20000.0) return std::min(ceiling, 10.0);
  return 1.0;
}


}  // namespace

System &System::instance() {
  static System system;
  return system;
}

VesselContext &System::context(VESSEL *vessel) {
  auto it = contexts_.find(vessel);
  if (it != contexts_.end()) return it->second;

  VesselContext &ctx = contexts_[vessel];
  ctx.vessel = vessel;

  const char *className = vessel->GetClassName();
  ctx.vesselClass = className ? className : "";

  // The strategies. The autopilot deliberately does not create its own, so that
  // the core can be flown against a stub in the harness, but that means the
  // plugin has to install them and this is the only place that can.
  ctx.autopilot.setGuidance(std::make_unique<guidance::DragProfileGuidance>());
  ctx.autopilot.setTerminal(std::make_unique<terminal::TaemTerminal>());

  VehicleProfile profile;
  if (loadProfileForClass(ctx.vesselClass, profile, ctx.profileError)) {
    ctx.autopilot.setProfile(profile);
    oapiWriteLogV("DeorbMFD: loaded profile for vessel class %s", ctx.vesselClass.c_str());
  } else {
    oapiWriteLogV("DeorbMFD: %s", ctx.profileError.c_str());
  }

  // The landing site choice, read once. Absent means the autopilot decides.
  if (loadSiteChoice(ctx.siteChoice, ctx.siteChoiceError)) {
    oapiWriteLogV("DeorbMFD: site.json asks for site '%s', runway %s",
                  ctx.siteChoice.site.empty() ? "(nearest)" : ctx.siteChoice.site.c_str(),
                  ctx.siteChoice.runway == 0 ? "(autopilot chooses)"
                                             : std::to_string(ctx.siteChoice.runway).c_str());
  } else if (!ctx.siteChoiceError.empty()) {
    oapiWriteLogV("DeorbMFD: %s - flying the default site instead",
                  ctx.siteChoiceError.c_str());
  }

  ctx.aeroCheck.start(ctx.vesselClass);
  refreshEnvironment(ctx);
  return ctx;
}

// Builds the list of landable bases and picks the one the choice asks for.
//
// The list is the whole planet's, ordered by distance. Which one is SELECTED is
// then a separate question with a defined answer for every case: the site named
// in site.json if it matches one, otherwise the shipped default if that matches,
// otherwise the nearest. An unknown name degrades to something flyable rather
// than to nothing, and the log says which happened.
void System::refreshSites(VesselContext &ctx) {
  double lon = 0.0, lat = 0.0, radius = 0.0;
  if (!ctx.vessel || ctx.vessel->GetEquPos(lon, lat, radius) == nullptr) return;

  std::string error;
  if (!listLandingSites(ctx.referenceBody, lat, lon, ctx.sites, error)) {
    ctx.siteError = error;
    ctx.runways.clear();
    return;
  }
  ctx.siteError.clear();

  const std::string wanted =
      ctx.siteChoice.site.empty() ? std::string(kDefaultSite) : ctx.siteChoice.site;

  ctx.siteIndex = 0;
  for (std::size_t i = 0; i < ctx.sites.size(); ++i) {
    if (ctx.sites[i].name.find(wanted) != std::string::npos) {
      ctx.siteIndex = static_cast<int>(i);
      break;
    }
  }

  ctx.runways = ctx.sites[ctx.siteIndex].runways;
  ctx.targetName = ctx.sites[ctx.siteIndex].name;
  ctx.runwayIndex = 0;
  ctx.runwayEnd = 0;

  oapiWriteLogV("DeorbMFD: %d landable base%s on this planet, nearest %s at %.0f km; "
                "flying to %s",
                static_cast<int>(ctx.sites.size()), ctx.sites.size() == 1 ? "" : "s",
                ctx.sites.front().name.c_str(), ctx.sites.front().range / 1000.0,
                ctx.targetName.c_str());
}

// Moves to another base. The runway resets, because a runway number belongs to
// the field it is at and carrying it across would silently land the vehicle on
// a strip nobody chose.
void System::cycleSite(VesselContext &ctx, int direction) {
  if (ctx.sites.empty() || direction == 0) return;
  const int n = static_cast<int>(ctx.sites.size());
  ctx.siteIndex = ((ctx.siteIndex + (direction > 0 ? 1 : -1)) % n + n) % n;

  ctx.runways = ctx.sites[ctx.siteIndex].runways;
  ctx.targetName = ctx.sites[ctx.siteIndex].name;
  ctx.runwayIndex = 0;
  ctx.runwayEnd = 0;
  ctx.runwayPinned = true;   // a hand made choice is a choice
  applyRunway(ctx);
}

// Moves through every END of every runway the current base has, which is what a
// pilot is actually choosing between: 33 and 15 are two different approaches to
// one strip and neither is a substitute for the other.
void System::cycleRunway(VesselContext &ctx, int direction) {
  if (ctx.runways.empty() || direction == 0) return;
  const int ends = static_cast<int>(ctx.runways.size()) * 2;
  int at = ctx.runwayIndex * 2 + (ctx.runwayEnd != 0 ? 1 : 0);
  at = ((at + (direction > 0 ? 1 : -1)) % ends + ends) % ends;
  ctx.runwayIndex = at / 2;
  ctx.runwayEnd = at % 2;
  ctx.runwayPinned = true;
  applyRunway(ctx);
}

// Writes the current selection to site.json, so it survives the session.
bool System::saveChoice(VesselContext &ctx, std::string &error) {
  ctx.siteChoice.site = ctx.targetName;
  ctx.siteChoice.runway =
      ctx.runways.empty() ? 0 : ctx.runways[ctx.runwayIndex].designator(ctx.runwayEnd);
  ctx.siteChoice.loaded = true;
  return saveSiteChoice(ctx.siteChoice, error);
}

// Gives the choice back to the autopilot: no site, no runway, decide for me.
// The file is written rather than deleted, so the state is explicit and a pilot
// who looks at it later sees a statement instead of an absence.
void System::clearChoice(VesselContext &ctx) {
  ctx.siteChoice = nav::SiteChoice{};
  ctx.siteChoice.loaded = true;
  ctx.runwayPinned = false;
  std::string error;
  saveSiteChoice(ctx.siteChoice, error);
  refreshSites(ctx);
  applyRunway(ctx);
}

// Honours a runway designator from site.json, if there is one.
//
// A designator names an END - 33 and 15 are the two ends of one strip and they
// face opposite ways - so this searches both ends of every runway the base has.
// Not finding it is not fatal: the log says so and the autopilot chooses, which
// is better than refusing to land because a number was mistyped.
void System::selectRequestedRunway(VesselContext &ctx) {
  ctx.runwayPinned = false;
  if (ctx.siteChoice.runway == 0 || ctx.runways.empty()) return;

  for (std::size_t i = 0; i < ctx.runways.size(); ++i) {
    for (int end = 0; end < 2; ++end) {
      if (ctx.runways[i].designator(end) != ctx.siteChoice.runway) continue;
      ctx.runwayIndex = static_cast<int>(i);
      ctx.runwayEnd = end;
      ctx.runwayPinned = true;
      return;
    }
  }

  oapiWriteLogV("DeorbMFD: site.json asks for runway %d and %s has none. "
                "The autopilot will choose.",
                ctx.siteChoice.runway, ctx.targetName.c_str());
}

void System::applyRunway(VesselContext &ctx) {
  if (ctx.runways.empty()) return;
  ctx.runwayIndex = std::max(0, std::min(ctx.runwayIndex,
                                         static_cast<int>(ctx.runways.size()) - 1));
  ctx.runwayEnd = ctx.runwayEnd != 0 ? 1 : 0;

  const nav::Runway &runway = ctx.runways[ctx.runwayIndex];
  const int designator = runway.designator(ctx.runwayEnd);
  const Target target = runway.target(ctx.runwayEnd);
  if (!target.valid) return;
  ctx.autopilot.setTarget(target);

  // Both ends, so the autopilot can choose between the four approaches rather
  // than fly the one this function happened to nominate. The nominated end
  // stays the initial target and remains what the entry aims at.
  //
  // The runway ALWAYS goes over. A named designator pins the END inside the
  // selection rather than replacing the selection.
  //
  // This used to withhold the runway entirely when the end was pinned, and the
  // comment claimed the side of the cone was still chosen. It was not: without
  // a runway the selector has nothing to select among, and hac_side, rwy_end
  // and appr_cost read zero for the whole of the Habana deorbit of 2026-08-28.
  // Four candidate approaches became one, the shortest of them, and the vehicle
  // arrived with 29.4 km of surplus energy height it had no path left to spend.
  // It overflew the threshold and hit the ground 10 km short.
  //
  // The side is worth tens of kilometres of path and it is the terminal phase's
  // only real lever against a surplus. A pilot who writes "33" has chosen a
  // direction, not a trajectory.
  ctx.autopilot.setRunway(runway, ctx.runwayPinned ? ctx.runwayEnd : -1);

  oapiWriteLogV("DeorbMFD: landing site %s runway %02d%s, heading %.1f deg, length %.0f m",
                ctx.targetName.c_str(), designator,
                ctx.runwayPinned ? " (end preferred, side chosen)"
                                 : " (autopilot chooses end and side)",
                target.heading * 180.0 / 3.14159265358979323846, runway.length);
}

void System::refreshEnvironment(VesselContext &ctx) {
  if (!ctx.vessel) return;

  OBJHANDLE hRef = ctx.vessel->GetSurfaceRef();
  if (!hRef) hRef = ctx.vessel->GetGravityRef();
  if (!hRef) {
    ctx.lastError = "no reference body";
    return;
  }
  ctx.referenceBody = hRef;

  PlanetModel planet;
  if (!adapter::readPlanetModel(hRef, planet)) {
    ctx.lastError = "reference body is not a planet";
    return;
  }
  ctx.autopilot.setPlanet(planet);

  // The landing site, with its runway read from the simulator's own base
  // configuration. Taking the nearest base and leaving the heading at zero, as
  // this did before, gave the terminal phase a runway pointing due north at
  // whatever field happened to be closest at the moment of engaging: from an
  // entry interface over the Pacific that is a field on the west coast, not the
  // one the vehicle is aimed at.
  // One path, not two. refreshSites builds the whole planet's list and selects
  // the site the choice asks for; selectRequestedRunway honours a designator if
  // there is one; applyRunway hands the result to the autopilot. Running
  // findLandingSite alongside it, as this briefly did, meant two pieces of code
  // deciding the same thing and only one of them being visible in the log.
  refreshSites(ctx);
  if (ctx.sites.empty()) {
    oapiWriteLogV("DeorbMFD: landing site: %s", ctx.siteError.c_str());
  } else {
    selectRequestedRunway(ctx);
    applyRunway(ctx);
  }

  ctx.lastError.clear();
}

namespace {

// Places the vessel at the attitude the autopilot is asking for, exactly.
//
// Built as a rotation matrix rather than as the three angles a scenario file
// carries, because SetRotationMatrix states its own contract - columns
// orthonormal, local to global - while the Euler convention behind AROT is not
// written down in any header here and would have to be guessed at.
void applyCommandedAttitude(VesselContext &ctx) {
  const VehicleState &state = ctx.state;
  const Command &command = ctx.command;

  // Planet-fixed to the local horizon, whose axes Orbiter states on HorizonRot:
  // x east, y up, z north.
  const double cl = std::cos(state.lat), sl = std::sin(state.lat);
  const double co = std::cos(state.lon), so = std::sin(state.lon);
  const Vec3 vertical{cl * co, cl * so, sl};
  const Vec3 east{-so, co, 0.0};
  const Vec3 north = cross(vertical, east);

  const VECTOR3 noseHorizon = _V(dot(command.attitudeNose, east), dot(command.attitudeNose, vertical),
                                 dot(command.attitudeNose, north));
  const VECTOR3 upHorizon = _V(dot(command.attitudeUp, east), dot(command.attitudeUp, vertical),
                               dot(command.attitudeUp, north));

  // Horizon to global, as the SDK actually spells it: two transforms, not one,
  // and the first of them is the INVERSE of the one that was here.
  //
  // VesselAPI.h documents HorizonRot as taking a vector in local VESSEL
  // coordinates and returning it in local horizon coordinates - "\param [in]
  // rloc", "\param [out] rhorizon" - and names HorizonInvRot as the operation
  // in the other direction. This code held horizon vectors and fed them to
  // HorizonRot, then used the result as though it were global. So it applied
  // the wrong transform and then mislabelled its output, and the attitude the
  // vessel was placed at was neither the commanded one nor any fixed rotation
  // of it: it varied with the vessel's own attitude at the moment of the snap.
  //
  // Composed properly: horizon to vessel with HorizonInvRot, vessel to global
  // with GlobalRot, both taken from the header rather than from memory.
  VECTOR3 noseLocal{0.0, 0.0, 0.0}, upLocal{0.0, 0.0, 0.0};
  ctx.vessel->HorizonInvRot(noseHorizon, noseLocal);
  ctx.vessel->HorizonInvRot(upHorizon, upLocal);

  VECTOR3 nose{0.0, 0.0, 0.0}, up{0.0, 0.0, 0.0};
  ctx.vessel->GlobalRot(noseLocal, nose);
  ctx.vessel->GlobalRot(upLocal, up);

  const double noseLength = std::sqrt(dotp(nose, nose));
  if (noseLength < 1e-9) return;
  nose = nose / noseLength;
  up = up - nose * dotp(up, nose);
  const double upLength = std::sqrt(dotp(up, up));
  if (upLength < 1e-9) return;
  up = up / upLength;

  const VECTOR3 right = _V(up.y * nose.z - up.z * nose.y, up.z * nose.x - up.x * nose.z,
                           up.x * nose.y - up.y * nose.x);

  MATRIX3 R;
  R.m11 = right.x; R.m12 = up.x; R.m13 = nose.x;
  R.m21 = right.y; R.m22 = up.y; R.m23 = nose.y;
  R.m31 = right.z; R.m32 = up.z; R.m33 = nose.z;
  ctx.vessel->SetRotationMatrix(R);
  ctx.vessel->SetAngularVel(_V(0.0, 0.0, 0.0));
  oapiWriteLog(const_cast<char *>(
      "DeorbMFD: DEORB_TRIMSTART set, vessel placed at the commanded attitude and stopped"));
}

}  // namespace

bool engageAutopilot(VesselContext &ctx) {
  if (!ctx.vessel || !ctx.stateValid) return false;

  // Arm the burn with what this vessel can actually spend, surveyed off its own
  // engine rather than configured. Above the atmosphere that means the
  // autopilot flies the deorbit as well; inside it there is nothing to burn for
  // and the budget stays at zero, so it starts at the entry interface.
  const MainEngine engine = surveyMainEngine(ctx.vessel);
  const bool inSpace = ctx.state.dynPressure < 1.0;
  ctx.autopilot.setDeorbitBudget(inSpace ? engine.deltaV : 0.0, engine.acceleration);

  const bool ok = ctx.autopilot.engage(ctx.state);

  // The terminal geometry, once configure() has produced it.
  //
  // Here and not at runway selection: the geometry does not exist until the
  // autopilot engages, which is why the first attempt printed nothing. It is
  // written out because every hand reconstruction of these numbers during
  // 2026-08-25 came out slightly wrong, and each one produced a confident and
  // incorrect account of a flight - including a design drawing that disagreed
  // with the module that then flew it.
  if (const deorb::terminal::TaemTerminal *taem =
          dynamic_cast<const deorb::terminal::TaemTerminal *>(
              ctx.autopilot.terminalStrategy())) {
    if (!taem->geometryReport().empty()) {
      oapiWriteLogV("DeorbMFD: %s", taem->geometryReport().c_str());
    }
  }

  oapiWriteLogV("DeorbMFD: engage %s, status %s", ok ? "accepted" : "REFUSED",
                ctx.autopilot.status().c_str());
  oapiWriteLogV("DeorbMFD: engine %.0f m/s available, %.2f m/s2, %.0f kg propellant",
                engine.deltaV, engine.acceleration, engine.propellant);

  // The planet exactly as Orbiter reports it, and the state the window was
  // computed at. Anything reproducing this engagement offline has to start from
  // these and not from a textbook Earth, because the reference drag profile is
  // built on the atmosphere and the range window follows from the profile.
  const PlanetModel &p = ctx.autopilot.planet();
  oapiWriteLogV("DeorbMFD: planet R %.0f mu %.6e omega %.9e rho0 %.4f H %.0f a0 %.1f",
                p.meanRadius, p.mu, p.rotationRate, p.surfaceDensity, p.scaleHeight,
                p.speedOfSoundSL);
  oapiWriteLogV("DeorbMFD: probe --state %.4f %.4f %.0f %.1f %.4f %.1f --target %.4f %.4f %.1f"
                " --budget %.0f --mass %.0f --mach %.4f",
                ctx.state.lat * 57.29577951308232, ctx.state.lon * 57.29577951308232,
                ctx.state.altitude, ctx.state.groundSpeed, ctx.state.fpa * 57.29577951308232,
                ctx.state.heading * 57.29577951308232,
                ctx.autopilot.target().lat * 57.29577951308232,
                ctx.autopilot.target().lon * 57.29577951308232,
                ctx.autopilot.target().heading * 57.29577951308232,
                engine.deltaV, ctx.state.mass, ctx.state.mach);
  for (const std::string &line : ctx.autopilot.burnReport()) {
    oapiWriteLogV("DeorbMFD:   %s", line.c_str());
  }
  return ok;
}

void System::step(double simt, double simdt) {
  // Traced once, not every frame. A crash on the first step leaves a log that
  // ends wherever it got to, and without these the log ends at the last thing
  // Orbiter itself printed, which says nothing about which of our calls did it.
  static bool traced = false;
  const bool trace = !traced;
  traced = true;
  if (trace) oapiWriteLog(const_cast<char *>("DeorbMFD: first step entered"));

  for (auto &entry : contexts_) {
    VesselContext &ctx = entry.second;
    if (!ctx.vessel) continue;

    const OBJHANDLE hRef = ctx.vessel->GetSurfaceRef();
    if (hRef && hRef != ctx.referenceBody) refreshEnvironment(ctx);

    if (trace) oapiWriteLog(const_cast<char *>("DeorbMFD: reading vehicle state"));
    ctx.stateValid = adapter::readVehicleState(ctx.vessel, ctx.autopilot.planet(), simt, ctx.state);
    if (!ctx.stateValid) continue;
    if (trace) {
      oapiWriteLogV("DeorbMFD: state read: lat %.4f lon %.4f alt %.0f m, "
                    "ground %.1f m/s, fpa %.3f deg, heading %.1f deg",
                    ctx.state.lat * 57.29577951308232, ctx.state.lon * 57.29577951308232,
                    ctx.state.altitude, ctx.state.groundSpeed,
                    ctx.state.fpa * 57.29577951308232,
                    ctx.state.heading * 57.29577951308232);
    }

    // The attitude measurement owns the vessel while it runs. It is a
    // measurement and not a flight, so nothing else may write to the same
    // effectors underneath it.
    if (ctx.rcsCheck.start(ctx.vesselClass) && ctx.rcsCheck.step(ctx.vessel, ctx.autopilot.profile(), simt)) {
      continue;
    }

    // Headless engagement. A console run has no MFD and therefore nobody to
    // press ENG, and a batch harness that cannot start a flight can only ever
    // test the parts before the flight. Set DEORB_AUTOENGAGE to have the
    // autopilot engage itself on the first valid state.
    if (!ctx.autoEngageTried && !ctx.autopilot.engaged()) {
      const char *automatic = std::getenv("DEORB_AUTOENGAGE");
      if (automatic && automatic[0] != '0') {
        ctx.autoEngageTried = true;
        oapiWriteLog(const_cast<char *>("DeorbMFD: DEORB_AUTOENGAGE set, engaging"));
        engageAutopilot(ctx);
      }
    }

    ctx.aeroCheck.sample(ctx.vessel, ctx.autopilot.profile(), simt);
    if (trace) oapiWriteLog(const_cast<char *>("DeorbMFD: aero check sampled"));

    // What the pitch controls managed last step, handed to the guidance before
    // it decides what to ask for this step. This is the only feedback path from
    // the effectors back into the core, and it exists because the alternative is
    // modelling the vehicle's pitching moment, which nobody has measured.
    ctx.state.pitchAuthority = ctx.effectors.state().pitchAuthority;

    ctx.command = ctx.autopilot.update(ctx.state, simdt);

    // Time acceleration for unattended runs. Applied after the command, because
    // the burn arm of the schedule reads the throttle the guidance just asked
    // for rather than the one the engine had last step - a warp that drops one
    // step late has already integrated the ignition at the wrong resolution.
    //
    // Only ever set when it CHANGES. oapiSetTimeAcceleration broadcasts
    // opcTimeAccChanged to every loaded DLL, so writing the same number every
    // frame would be a message storm through the whole plugin set.
    {
      const double want =
          batchTimeWarp(headless_, ctx.state, ctx.command,
                        ctx.state.altitude - ctx.autopilot.target().elevation,
                        ctx.autopilot.burnCountdown(),
                        ctx.autopilot.phase() == Phase::DeorbitCoast);
      // Not while the simulation is paused.
      //
      // oapiGetTimeAcceleration returns 0 when paused, so the test below saw a
      // difference and set the acceleration - which resumes the simulation. The
      // module was taking the pause key away from the pilot, and the log has the
      // fingerprint: a "time acceleration 0 -> 1" line the moment it happened.
      //
      // A pause is the one command that must always belong to the person at the
      // keyboard.
      // Set it only when the SCHEDULE changes its mind, never to enforce it.
      //
      // This compared the schedule's wish against the current acceleration every
      // step, so any change the pilot made was undone within one frame: the
      // module held the time controls for the whole flight and would not give
      // them back. Reported from the cockpit as "I cannot set the acceleration
      // myself", which is exactly what it was.
      //
      // Now the module acts at its own phase boundaries - out of warp before
      // ignition, back up for the coast, down to ten for the entry, down to one
      // below twenty kilometres - and between them the pilot has the keys. If
      // they choose to sit at one through the coast, that is their flight.
      //
      // Not while paused either. oapiGetTimeAcceleration returns 0 when paused,
      // so the old test saw a difference and resumed the simulation. A pause is
      // the one command that must always belong to the person at the keyboard.
      const double now = oapiGetTimeAcceleration();
      const bool scheduleChanged = std::fabs(want - ctx.lastScheduledWarp) > 1e-6;
      if (want > 0.0) ctx.lastScheduledWarp = want;
      if (want > 0.0 && scheduleChanged && !oapiGetPause() && now > 0.0 &&
          std::fabs(now - want) > 1e-6) {
        oapiWriteLogV("DeorbMFD: time acceleration %.0f -> %.0f (q %.0f Pa, height %.0f m)",
                      now, want, ctx.state.dynPressure,
                      ctx.state.altitude - ctx.autopilot.target().elevation);
        oapiSetTimeAcceleration(want);
      }
    }

    // The black box runs whether or not the autopilot is flying.
    //
    // It used to open on the first ENGAGED step, which means a hand flown
    // approach leaves no trace at all and cannot be compared with anything. That
    // is exactly backwards: a flight flown by the pilot is the one worth having
    // a recording of, because it is the only one that says what the guidance
    // SHOULD have done.
    //
    // Disengaged, the command columns carry what the guidance would have
    // commanded at that instant and the effector columns carry what the vehicle
    // was actually given. Reading the two side by side is the comparison, and it
    // costs nothing to keep.
    if (!ctx.recording) {
      ctx.recorder.start(ctx.vesselClass);
      ctx.recording = true;
    }
    ctx.recorder.sample(ctx.vessel, ctx.autopilot, ctx.state, ctx.command,
                        ctx.effectors.state(), simt);

    // Ballast overboard, once, after the burn and before the atmosphere.
    //
    // The guidance states the heaviest mass it can fly this entry at, from the
    // vehicle's own lift curve and the dynamic pressure its pitch effectors can
    // hold the scheduled attitude against. Above that figure there is no bank
    // angle and no attitude that saves the entry, because a glide simply needs
    // the pressure it needs, so the only remaining variable is the mass itself.
    //
    // Deliberately not at engage: while the burn is still to come its
    // propellant is not ballast, it is the mission. The reserve below is what
    // the remaining burn still needs by the rocket equation, so this can run at
    // any point without ever taking fuel the flight has a use for.
    const Phase phase = ctx.autopilot.phase();
    const bool burning = phase == Phase::DeorbitCoast || phase == Phase::DeorbitBurn;
    if (!ctx.dumped && ctx.autopilot.engaged() && !burning) {
      ctx.dumped = true;
      const guidance::IGuidance *strategy = ctx.autopilot.guidanceStrategy();
      // At the mean radius rather than at altitude: gravity is largest there
      // and the limit is therefore the tightest the entry will meet.
      const double limit =
          strategy ? strategy->maxEntryMass(ctx.autopilot.planet().meanRadius) : 0.0;
      if (limit > 0.0) {
        const MainEngine engine = surveyMainEngine(ctx.vessel);
        double reserve = 0.0;
        const double remaining = ctx.autopilot.burnRemaining();
        if (remaining > 0.0 && engine.exhaustVelocity > 0.0) {
          reserve = ctx.vessel->GetMass() * (1.0 - std::exp(-remaining / engine.exhaustVelocity));
        }
        const double before = ctx.vessel->GetMass();
        const double dumped = dumpMainPropellant(ctx.vessel, limit, reserve);
        oapiWriteLogV("DeorbMFD: entry mass %.0f kg, limit %.0f kg, dumped %.0f kg, reserve %.0f kg",
                      before, limit, dumped, reserve);
      }
    }

    // What the terminal phase decided about its own starting leg.
    if (!ctx.startReported) {
      const terminal::ITerminal *t = ctx.autopilot.terminalStrategy();
      if (t && !t->startReport().empty()) {
        oapiWriteLogV("DeorbMFD: %s", t->startReport().c_str());
        ctx.startReported = true;
      }
    }

    // The approach candidates, once, at the moment the choice is actually made.
    // It happens at the terminal handover rather than at engage, so logging it
    // from engage prints nothing.
    if (!ctx.approachReported && !ctx.autopilot.approachReport().empty()) {
      for (const std::string &line : ctx.autopilot.approachReport()) {
        oapiWriteLogV("DeorbMFD: approach %s", line.c_str());
      }
      ctx.approachReported = true;
    }

    // Snap to the commanded attitude once, on the first engaged step, when the
    // harness asks for it.
    //
    // A scenario carries a position and a velocity but nothing about which way
    // the vehicle is facing, so a hand written entry scenario drops the glider
    // into the airflow at whatever attitude the file happened to leave it. From
    // fifty seven degrees the wrong way at Mach twenty four it takes the best
    // part of a minute to turn round, and during that minute it passes through
    // the low angles of attack where lift-to-drag is four times what the entry
    // wants. Measured: the vehicle left the interface at sixty kilometres and
    // was thrown back out to a hundred, with the drag it was supposed to be
    // holding down at a fiftieth of the reference.
    //
    // This is a test rig facility and not flight code: it sets the initial
    // condition a scenario cannot state, so a batch run exercises the guidance
    // rather than a transient the guidance was never given a chance to avoid.
    if (!ctx.trimmed && ctx.autopilot.engaged() && ctx.command.attitudeValid) {
      const char *trim = std::getenv("DEORB_TRIMSTART");
      if (trim && trim[0] != '0') {
        ctx.trimmed = true;
        applyCommandedAttitude(ctx);
      }
    }
    if (trace) oapiWriteLog(const_cast<char *>("DeorbMFD: guidance updated"));

    // And now it reaches the vessel. Everything above this line was a library;
    // this is the line that makes it an autopilot.
    //
    // Released once on the way out rather than held at zero afterwards. Writing
    // a level every step while disengaged would keep overwriting the permanent
    // setting the pilot is entitled to, and the whole point of the permanent
    // and transient split is that the two of us can share the surfaces.
    if (ctx.autopilot.engaged()) {
      ctx.effectors.apply(ctx.vessel, ctx.autopilot.profile(), ctx.state, ctx.command, simdt);

      ctx.flying = true;
    } else if (ctx.flying) {
      // Controls back to the pilot. The recorder stays open: disengaging is
      // precisely when what happens next is worth having on record.
      ctx.effectors.release(ctx.vessel);
      ctx.flying = false;
    }
  }
}

void System::attachFocusVessel() {
  VESSEL *focus = oapiGetFocusInterface();
  if (focus) context(focus);
}

void System::removeVessel(OBJHANDLE hVessel) {
  VESSEL *vessel = oapiGetVesselInterface(hVessel);
  if (!vessel) return;
  contexts_.erase(vessel);
}

void System::clear() { contexts_.clear(); }

}  // namespace adapter
}  // namespace deorb

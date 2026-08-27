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

  ctx.aeroCheck.start(ctx.vesselClass);
  refreshEnvironment(ctx);
  return ctx;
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
  ctx.autopilot.setRunway(runway);

  oapiWriteLogV("DeorbMFD: landing site %s runway %02d, heading %.1f deg, length %.0f m",
                ctx.targetName.c_str(), designator,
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
  double lon = 0.0, lat = 0.0, radius = 0.0;
  if (ctx.vessel->GetEquPos(lon, lat, radius) != nullptr) {
    if (adapter::findLandingSite(hRef, lat, lon, kDefaultSite, ctx.runways, ctx.targetName,
                                 ctx.siteError)) {
      applyRunway(ctx);
    } else {
      oapiWriteLogV("DeorbMFD: landing site: %s", ctx.siteError.c_str());
    }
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

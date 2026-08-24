#include "deorb/adapter/System.h"

#include <windows.h>

#include "Orbitersdk.h"
#include "deorb/adapter/OrbiterAdapter.h"

namespace deorb {
namespace adapter {

System &System::instance() {
  static System system;
  return system;
}

VesselContext &System::context(VESSEL *vessel) {
  auto it = contexts_.find(vessel);
  if (it != contexts_.end()) return it->second;

  VesselContext &ctx = contexts_[vessel];
  ctx.vessel = vessel;
  refreshEnvironment(ctx);
  return ctx;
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

  // Provisional target: the nearest base Orbiter knows about. Runway geometry
  // comes from the base configuration file and is not read yet.
  double lon = 0.0, lat = 0.0, radius = 0.0;
  if (ctx.vessel->GetEquPos(lon, lat, radius) != nullptr) {
    Target target;
    std::string name;
    if (adapter::findNearestBase(hRef, lat, lon, target, name)) {
      ctx.autopilot.setTarget(target);
      ctx.targetName = name;
    }
  }

  ctx.lastError.clear();
}

void System::step(double simt, double simdt) {
  for (auto &entry : contexts_) {
    VesselContext &ctx = entry.second;
    if (!ctx.vessel) continue;

    const OBJHANDLE hRef = ctx.vessel->GetSurfaceRef();
    if (hRef && hRef != ctx.referenceBody) refreshEnvironment(ctx);

    ctx.stateValid = adapter::readVehicleState(ctx.vessel, ctx.autopilot.planet(), simt, ctx.state);
    if (!ctx.stateValid) continue;

    ctx.command = ctx.autopilot.update(ctx.state, simdt);

    // Nothing is written back to the vessel yet: the effector mapping and the
    // guidance strategies are not implemented, and a half-connected autopilot
    // that moves control surfaces would be worse than one that does not.
  }
}

void System::removeVessel(OBJHANDLE hVessel) {
  VESSEL *vessel = oapiGetVesselInterface(hVessel);
  if (!vessel) return;
  contexts_.erase(vessel);
}

void System::clear() { contexts_.clear(); }

}  // namespace adapter
}  // namespace deorb

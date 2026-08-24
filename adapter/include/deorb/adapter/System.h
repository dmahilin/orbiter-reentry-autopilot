// Per-vessel autopilot bookkeeping.
//
// One Autopilot instance per vessel that has ever opened the MFD. The
// simulation step drives every live context; the MFD only reads. Guidance never
// runs inside a draw call, because MFD repaint frequency is a user setting and
// has nothing to do with the integration step.

#ifndef DEORB_ADAPTER_SYSTEM_H
#define DEORB_ADAPTER_SYSTEM_H

#include <map>
#include <string>

#include "deorb/adapter/AeroCheck.h"
#include "deorb/core/Autopilot.h"
#include "deorb/core/Types.h"

class VESSEL;
typedef void *OBJHANDLE;

namespace deorb {
namespace adapter {

struct VesselContext {
  VESSEL *vessel = nullptr;
  Autopilot autopilot;

  VehicleState state;
  Command command;

  OBJHANDLE referenceBody = nullptr;
  std::string targetName;
  std::string vesselClass;
  std::string profileError;  // empty when a profile was loaded
  std::string lastError;
  bool stateValid = false;

  AeroCheck aeroCheck;
};

class System {
 public:
  static System &instance();

  // Returns the context for a vessel, creating it on first use.
  VesselContext &context(VESSEL *vessel);

  // Advances every live context. Called from clbkPreStep.
  void step(double simt, double simdt);

  // Creates a context for the vessel that currently has input focus. Called at
  // session start so headless runs collect telemetry without anyone opening
  // the MFD first.
  void attachFocusVessel();

  void removeVessel(OBJHANDLE hVessel);
  void clear();

 private:
  System() = default;

  // Refreshes planet and target data when the reference body changes.
  void refreshEnvironment(VesselContext &ctx);

  std::map<VESSEL *, VesselContext> contexts_;
};

}  // namespace adapter
}  // namespace deorb

#endif  // DEORB_ADAPTER_SYSTEM_H

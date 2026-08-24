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
  std::string lastError;
  bool stateValid = false;
};

class System {
 public:
  static System &instance();

  // Returns the context for a vessel, creating it on first use.
  VesselContext &context(VESSEL *vessel);

  // Advances every live context. Called from clbkPreStep.
  void step(double simt, double simdt);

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

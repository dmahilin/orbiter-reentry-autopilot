#include "deorb/core/Phase.h"

namespace deorb {

const char *phaseName(Phase phase) {
  switch (phase) {
    case Phase::Standby: return "STANDBY";
    case Phase::Preentry: return "PREENTRY";
    case Phase::TemperatureControl: return "TEMP CTRL";
    case Phase::EquilibriumGlide: return "EQ GLIDE";
    case Phase::ConstantDrag: return "CONST DRAG";
    case Phase::Transition: return "TRANSITION";
    case Phase::Taem: return "TAEM";
    case Phase::Approach: return "APPROACH";
    case Phase::Rollout: return "ROLLOUT";
    case Phase::Complete: return "COMPLETE";
    case Phase::Aborted: return "ABORT";
    case Phase::DeorbitCoast: return "DEORBIT";
    case Phase::DeorbitBurn: return "BURN";
  }
  return "UNKNOWN";
}

bool isEntryPhase(Phase phase) {
  switch (phase) {
    case Phase::Preentry:
    case Phase::TemperatureControl:
    case Phase::EquilibriumGlide:
    case Phase::ConstantDrag:
    case Phase::Transition:
      return true;
    default:
      return false;
  }
}

bool isDeorbitPhase(Phase phase) {
  return phase == Phase::DeorbitCoast || phase == Phase::DeorbitBurn;
}

}  // namespace deorb

// Entry guidance strategy interface.
//
// One implementation exists in v1: drag-profile tracking for a lifting entry.
// Bank-only capsule entry, ballistic entry and powered descent are later
// versions and must fit behind this interface without changing it, which is why
// the interface talks about reference and error rather than about drag.

#ifndef DEORB_CORE_GUIDANCE_IGUIDANCE_H
#define DEORB_CORE_GUIDANCE_IGUIDANCE_H

#include <string>

#include "deorb/core/Phase.h"
#include "deorb/core/Types.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/core/nav/Nav.h"

namespace deorb {
namespace guidance {

// What the strategy is regulating right now, in whatever unit it regulates.
// The MFD plots reference against actual without knowing which law is running.
struct Diagnostics {
  const char *regulatedQuantity = "";  // e.g. "DRAG"
  double reference = 0.0;              // commanded value of that quantity
  double actual = 0.0;                 // measured value
  double error = 0.0;                  // actual minus reference
  double rangeError = 0.0;             // predicted range minus range to go [m]
  double commandedBankMagnitude = 0.0; // before the sign is applied [rad]
  int bankSign = 1;                    // +1 or -1, set by the lateral loop
  bool lateralReversalPending = false;
};

class IGuidance {
 public:
  virtual ~IGuidance() = default;

  virtual const char *name() const = 0;

  // Accepts the vehicle profile and planet. Returns false and fills error when
  // the profile lacks something this strategy needs.
  virtual bool configure(const VehicleProfile &profile, const PlanetModel &planet,
                         std::string &error) = 0;

  // Called once when the strategy takes control.
  virtual void reset(const VehicleState &state, const nav::NavSolution &navSolution) = 0;

  // Told by the autopilot what the terminal phase will consume, so range
  // control can aim to arrive with that much still to fly.
  virtual void setTerminalRange(double range) = 0;

  virtual Phase phase() const = 0;

  virtual Command update(const VehicleState &state, const nav::NavSolution &navSolution,
                         const Target &target, double dt) = 0;

  // True once the terminal interface conditions are met and the terminal
  // strategy should take over.
  virtual bool handover(const VehicleState &state,
                        const nav::NavSolution &navSolution) const = 0;

  virtual const Diagnostics &diagnostics() const = 0;
};

}  // namespace guidance
}  // namespace deorb

#endif  // DEORB_CORE_GUIDANCE_IGUIDANCE_H

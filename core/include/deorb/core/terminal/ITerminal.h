// Terminal phase strategy interface.
//
// One implementation exists in v1: TAEM, heading alignment cone and runway
// landing. Parachute sequencing and powered soft landing are later versions and
// must fit behind this interface unchanged.

#ifndef DEORB_CORE_TERMINAL_ITERMINAL_H
#define DEORB_CORE_TERMINAL_ITERMINAL_H

#include <string>

#include "deorb/core/Phase.h"
#include "deorb/core/Types.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/core/nav/Nav.h"

namespace deorb {
namespace terminal {

struct Diagnostics {
  const char *regulatedQuantity = "";
  double reference = 0.0;
  double actual = 0.0;
  double error = 0.0;
  double altitudeError = 0.0;    // above or below the reference profile [m]
  double lateralError = 0.0;     // distance from the extended centreline [m]
  double energyMargin = 0.0;     // energy over weight minus the reference [m]
  bool onHac = false;            // flying the heading alignment cone
};

class ITerminal {
 public:
  virtual ~ITerminal() = default;

  virtual const char *name() const = 0;

  virtual bool configure(const VehicleProfile &profile, const PlanetModel &planet,
                         std::string &error) = 0;

  virtual void reset(const VehicleState &state, const nav::NavSolution &navSolution,
                     const Target &target) = 0;

  virtual Phase phase() const = 0;

  virtual Command update(const VehicleState &state, const nav::NavSolution &navSolution,
                         const Target &target, double dt) = 0;

  // Ground range this phase consumes between the terminal interface and
  // touchdown. The entry range control has to leave exactly this much unflown,
  // so it is asked for rather than written down: a number in the profile would
  // be one more invented constant, and a wrong one puts the entry long or short
  // by the difference.
  virtual double consumedRange() const = 0;

  // True at wheel stop.
  virtual bool finished(const VehicleState &state) const = 0;

  virtual const Diagnostics &diagnostics() const = 0;
};

}  // namespace terminal
}  // namespace deorb

#endif  // DEORB_CORE_TERMINAL_ITERMINAL_H

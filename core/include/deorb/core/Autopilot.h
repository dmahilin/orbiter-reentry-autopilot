// Top-level guidance orchestration.
//
// Owns the navigation solution and sequences the entry strategy into the
// terminal strategy. Contains no control law of its own: everything that
// computes a demand lives behind IGuidance or ITerminal.

#ifndef DEORB_CORE_AUTOPILOT_H
#define DEORB_CORE_AUTOPILOT_H

#include <memory>
#include <string>

#include "deorb/core/Phase.h"
#include "deorb/core/Types.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/core/guidance/IGuidance.h"
#include "deorb/core/nav/Nav.h"
#include "deorb/core/terminal/ITerminal.h"

namespace deorb {

class Autopilot {
 public:
  Autopilot();
  ~Autopilot();

  Autopilot(const Autopilot &) = delete;
  Autopilot &operator=(const Autopilot &) = delete;

  void setPlanet(const PlanetModel &planet);
  void setTarget(const Target &target);
  void setProfile(const VehicleProfile &profile);

  // The autopilot does not create its strategies: the caller chooses which ones
  // to install, which is what makes the core testable against the 3-DOF model
  // with a stub strategy.
  void setGuidance(std::unique_ptr<guidance::IGuidance> strategy);
  void setTerminal(std::unique_ptr<terminal::ITerminal> strategy);

  // Validates the profile against the installed strategies and arms the
  // autopilot. Returns false and fills status() with the reason.
  bool engage(const VehicleState &state);
  void disengage();

  bool engaged() const { return engaged_; }
  Phase phase() const { return phase_; }
  const std::string &status() const { return status_; }

  // One guidance step. Returns a command with valid == false whenever the
  // autopilot is not engaged or has nothing meaningful to command.
  Command update(const VehicleState &state, double dt);

  const nav::NavSolution &navSolution() const { return nav_; }
  const PlanetModel &planet() const { return planet_; }
  const Target &target() const { return target_; }
  const VehicleProfile &profile() const { return profile_; }
  const guidance::IGuidance *guidanceStrategy() const { return guidance_.get(); }
  const terminal::ITerminal *terminalStrategy() const { return terminal_.get(); }

 private:
  PlanetModel planet_;
  Target target_;
  VehicleProfile profile_;
  nav::NavSolution nav_;

  std::unique_ptr<guidance::IGuidance> guidance_;
  std::unique_ptr<terminal::ITerminal> terminal_;

  Phase phase_ = Phase::Standby;
  bool engaged_ = false;
  std::string status_ = "DISENGAGED";
};

}  // namespace deorb

#endif  // DEORB_CORE_AUTOPILOT_H

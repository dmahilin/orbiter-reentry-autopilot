#include "deorb/core/Autopilot.h"

#include <utility>
#include <vector>

namespace deorb {

Autopilot::Autopilot() = default;
Autopilot::~Autopilot() = default;

void Autopilot::setPlanet(const PlanetModel &planet) { planet_ = planet; }
void Autopilot::setTarget(const Target &target) { target_ = target; }
void Autopilot::setProfile(const VehicleProfile &profile) { profile_ = profile; }

void Autopilot::setGuidance(std::unique_ptr<guidance::IGuidance> strategy) {
  guidance_ = std::move(strategy);
}

void Autopilot::setTerminal(std::unique_ptr<terminal::ITerminal> strategy) {
  terminal_ = std::move(strategy);
}

bool Autopilot::engage(const VehicleState &state) {
  engaged_ = false;
  phase_ = Phase::Standby;

  if (!target_.valid) {
    status_ = "NO TARGET";
    return false;
  }
  if (planet_.meanRadius <= 0.0 || planet_.mu <= 0.0) {
    status_ = "NO PLANET DATA";
    return false;
  }
  if (!guidance_) {
    status_ = "NO GUIDANCE STRATEGY";
    return false;
  }
  if (!terminal_) {
    status_ = "NO TERMINAL STRATEGY";
    return false;
  }

  std::vector<std::string> missing;
  if (!profile_.validate(missing)) {
    status_ = "PROFILE INCOMPLETE: " + missing.front();
    return false;
  }

  std::string error;
  if (!guidance_->configure(profile_, planet_, error)) {
    status_ = "GUIDANCE: " + error;
    return false;
  }
  if (!terminal_->configure(profile_, planet_, error)) {
    status_ = "TERMINAL: " + error;
    return false;
  }

  // The entry has to know how much range the terminal phase will eat before it
  // can aim at anything. Asking the terminal is the only way that number is
  // ever right for a vehicle nobody has flown yet.
  guidance_->setTerminalRange(terminal_->consumedRange());

  nav_ = nav::solve(state, target_, planet_);
  guidance_->reset(state, nav_);
  phase_ = guidance_->phase();
  engaged_ = true;
  status_ = "ENGAGED";
  return true;
}

void Autopilot::disengage() {
  engaged_ = false;
  phase_ = Phase::Standby;
  status_ = "DISENGAGED";
}

Command Autopilot::update(const VehicleState &state, double dt) {
  nav_ = nav::solve(state, target_, planet_);

  Command command;
  if (!engaged_) return command;

  if (phase_ == Phase::Complete || phase_ == Phase::Aborted) return command;

  if (isEntryPhase(phase_)) {
    if (guidance_->handover(state, nav_)) {
      terminal_->reset(state, nav_, target_);
      phase_ = terminal_->phase();
      status_ = "TERMINAL";
    } else {
      command = guidance_->update(state, nav_, target_, dt);
      phase_ = guidance_->phase();
      return command;
    }
  }

  command = terminal_->update(state, nav_, target_, dt);
  phase_ = terminal_->phase();
  if (terminal_->finished(state)) {
    phase_ = Phase::Complete;
    status_ = "WHEEL STOP";
    command.valid = false;
  }
  return command;
}

}  // namespace deorb

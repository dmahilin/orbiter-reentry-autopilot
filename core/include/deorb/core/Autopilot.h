// Top-level guidance orchestration.
//
// Owns the navigation solution and sequences the entry strategy into the
// terminal strategy. Contains no control law of its own: everything that
// computes a demand lives behind IGuidance or ITerminal.

#ifndef DEORB_CORE_AUTOPILOT_H
#define DEORB_CORE_AUTOPILOT_H

#include <memory>
#include <string>
#include <vector>

#include "deorb/core/Phase.h"
#include "deorb/core/Types.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/core/deorbit/DeorbitSolver.h"
#include "deorb/core/guidance/IGuidance.h"
#include "deorb/core/nav/Nav.h"
#include "deorb/core/nav/Runway.h"
#include "deorb/core/nav/Wind.h"
#include "deorb/core/terminal/ApproachSelector.h"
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

  // The runway, both ends of it. Given this, the autopilot stops flying to a
  // target somebody nominated and starts choosing between the four approaches
  // the runway offers. Without it setTarget still works and the choice is not
  // made, which is what every flight before this did.
  //
  // preferredEnd states which threshold the pilot asked for, 0 or 1, or -1 for
  // none. It is a preference and not a restriction: the selection still looks
  // at all four approaches and yields the preference entirely if the named end
  // offers nothing flyable. Withholding the runway to pin an end is NOT the
  // same thing and cost a landing - see ApproachSelector::select.
  void setRunway(const nav::Runway &runway, int preferredEnd = -1);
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
  // The deorbit burn, from orbit. Setting a delta-v budget arms it; leaving it
  // at zero means the vehicle is already on its entry trajectory and the
  // autopilot starts at the entry interface, which is what the entry-only
  // scenario does.
  void setDeorbitBudget(double deltaV, double burnAcceleration);

  const deorbit::Solution &deorbitSolution() const { return burn_; }

  // What the burn search actually did, in a handful of lines.
  //
  // "No ignition point reaches the acceptance window" is true and useless. It
  // does not distinguish a budget too small from a window too narrow from an
  // orbital plane that never brings the site within reach, and those want three
  // different fixes. The search knows which, so it says which, and the same
  // lines go to the log and to the display rather than being reconstructed
  // twice in two places that can disagree.
  const std::vector<std::string> &burnReport() const { return burnReport_; }

  // Seconds until ignition, and the delta-v the burn still owes. Both are the
  // autopilot's own running numbers rather than something the display
  // recomputes, because a display that recomputes them can disagree with the
  // thing that acts on them, and then the instrument lies at exactly the moment
  // it matters most.
  double burnCountdown() const { return burnCountdown_; }
  double burnRemaining() const { return burnRemaining_; }

  // The burn problem exactly as this autopilot posed it.
  //
  // Published so an offline tool can re-run the identical search instead of
  // rebuilding an approximation of it. An approximation is worse than useless
  // here: a probe that fills the acceptance window slightly differently from
  // the flight answers a different question and reports the flight is fine.
  const deorbit::Problem &deorbitProblem() const { return burnProblem_; }

  const guidance::IGuidance *guidanceStrategy() const { return guidance_.get(); }
  const terminal::ITerminal *terminalStrategy() const { return terminal_.get(); }

  // The approach chosen and everything that was rejected, so a surprising
  // choice can be read off the display instead of guessed at.
  const terminal::ApproachOption &approach() const { return approach_; }
  const std::vector<terminal::ApproachOption> &approachOptions() const {
    return approachOptions_;
  }

  // One line per candidate, formed at the moment of choosing. The choice is
  // made once and flown to the ground, so the alternatives have to be recorded
  // then or not at all.
  const std::vector<std::string> &approachReport() const { return approachReport_; }

  // Whether the choice has become live, and which of the four the entry can
  // still deliver. Published because a recording that shows the choice without
  // showing when it became available cannot be read afterwards: the whole
  // question is WHERE the approach stopped being free, and that is this.
  bool approachLive() const { return approachLive_; }
  bool approachReachable(int end, int hacSide) const {
    return approachReachable_[terminal::ApproachSelector::optionIndex(end, hacSide)];
  }

  // The last reachability test itself: the range the entry can still fly at its
  // steepest and its shallowest, and what each approach asked of it. Published
  // because the elimination is otherwise invisible - a recording could show
  // that the choice changed but never why, and "why" is two numbers straddling
  // a third.
  double reachMin() const { return reachMin_; }
  double reachMax() const { return reachMax_; }
  double approachAsked(int end, int hacSide) const {
    return approachAsked_[terminal::ApproachSelector::optionIndex(end, hacSide)];
  }

 private:
  PlanetModel planet_;
  Target target_;
  VehicleProfile profile_;
  nav::NavSolution nav_;

  std::unique_ptr<guidance::IGuidance> guidance_;
  std::unique_ptr<terminal::ITerminal> terminal_;

  Phase phase_ = Phase::Standby;
  bool engaged_ = false;

  // The burn. Solved once at engagement, because the solution is a statement
  // about an orbit and the orbit does not change while the vehicle coasts on
  // it. Re-solving every cycle would only re-derive the same answer and let
  // numerical noise walk the ignition time about.
  deorbit::Problem burnProblem_;
  deorbit::Solution burn_;
  std::vector<std::string> burnReport_;
  double deorbitBudget_ = 0.0;        // [m/s]
  double burnAcceleration_ = 0.0;     // [m/s^2]
  double burnAccumulated_ = 0.0;      // delta-v spent so far [m/s]

  // The previous step's commanded contribution and its length, so the ledger
  // can be corrected by what the engine actually did without lagging a step
  // behind the decision that spends it.
  double burnLastCommanded_ = 0.0;    // [m/s]
  double burnLastStep_ = 0.0;         // [s]
  double burnCountdown_ = 0.0;        // to ignition [s]
  double burnRemaining_ = 0.0;        // delta-v still owed [m/s]
  double engageTime_ = 0.0;           // vehicle clock at engagement [s]
  bool burnComplete_ = false;

  // The burn phase, kept out of update() so the entry sequencing stays
  // readable. Returns false once the burn is finished and the entry should
  // take over.
  bool updateDeorbit(const VehicleState &state, double dt, Command &command);

  // Fills burnReport_ from the problem as posed and everything the search saw.
  void describeBurn(const deorbit::Problem &problem,
                    const std::vector<deorbit::Sample> &samples);

  // Approach selection. The runway is the input the choice cannot be made
  // without, so its presence is what switches the choice on.
  nav::Runway runway_;
  int preferredEnd_ = -1;
  bool haveRunway_ = false;
  terminal::ApproachSelector selector_;
  terminal::ApproachOption approach_;
  std::vector<terminal::ApproachOption> approachOptions_;
  std::vector<std::string> approachReport_;

  // Set the moment an approach is chosen, and cleared only by choosing a new
  // runway or by engaging again. The choice is a commitment, not a preference
  // held under review.
  bool approachLocked_ = false;

  // Which of the four approaches the entry can still deliver, indexed by
  // ApproachSelector::optionIndex, and a RATCHET: an approach that has left the
  // footprint is never re-admitted.
  //
  // The ratchet is not caution, it is what makes the test unable to chatter. A
  // predicate that only ever falls cannot oscillate, whatever noise is on the
  // quantity underneath it, and no hysteresis band has to be invented to hold
  // it still. The physics agrees with the ratchet in any case - the footprint
  // narrows as energy falls - so it only forbids what the numerics could do,
  // not what the vehicle could.
  bool approachReachable_[4] = {true, true, true, true};

  // True once the first approach fell out of the footprint, and never false
  // again. Before that the choice is not made at all, because it cannot matter:
  // all four are reachable, so being wrong costs one rescaling of a profile
  // that is rescaled every cycle anyway.
  //
  // Measured on the Habana deorbit of 2026-08-28. The entry's one lever, the
  // profile scale, was worth over a thousand kilometres of range between 4000
  // and 8000 km out, about fifty at 1000-2000 km, and about thirty-four at
  // 250-500 km. The four approaches to that runway are separated by 33 km, a
  // figure fixed by the geometry of the field and constant for the whole
  // flight. So the choice is forty times below the resolution of the entry's
  // own authority early on - the entry cannot express the difference - and
  // reaches it at a few hundred kilometres. That crossover is where this flag
  // turns over, and it is measured rather than set.
  bool approachLive_ = false;

  // What the entry has set aside for the terminal phase this cycle. The
  // reachability test needs it: the footprint describes the ENTRY's range, and
  // an approach's requiredRange is the whole way to the runway.
  double entryTerminalRange_ = 0.0;

  // The last reachability test, kept for the recording.
  double reachMin_ = 0.0;
  double reachMax_ = 0.0;
  double approachAsked_[4] = {0.0, 0.0, 0.0, 0.0};

  // No wind model yet. Stated as an object rather than as a zero so that the
  // day a real one arrives it is one assignment and not a rewrite of the
  // scoring.
  nav::NoWind wind_;

  // Scores the four approaches, updates the reachability ratchet, and applies
  // the result when the choice has become live: the target for the runway end,
  // the circle side for the terminal guidance.
  //
  // force is the handover, where the choice must be made whether or not it has
  // started to matter, because there is no later. Everywhere else it is false
  // and the call is free to decline, which is what it does for most of an
  // entry. Returns true when it committed on this call, so the caller knows the
  // target moved and the navigation has to be solved again.
  bool selectApproach(const VehicleState &state, bool force);

  // Every candidate with its scoring and why it was or was not taken, which is
  // what the MFD shows and what makes a surprising choice explicable.
  void writeApproachReport();

  // All four reachable again, and the choice not yet live. A new flight.
  void resetReachability();

  // Altitude the entry's reference says the vehicle will reach the terminal
  // interface at. Kept for the display, which otherwise has no way to show why
  // the terminal range moved.
  double terminalInterfaceAltitude_ = 0.0;
  std::string status_ = "DISENGAGED";
};

}  // namespace deorb

#endif  // DEORB_CORE_AUTOPILOT_H

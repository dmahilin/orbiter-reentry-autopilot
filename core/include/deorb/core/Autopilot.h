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
#include "deorb/core/plan/CaptureZone.h"
#include "deorb/core/plan/Route.h"
#include "deorb/core/plan/RouteBuilder.h"
#include "deorb/core/terminal/RouteEnergy.h"
#include "deorb/core/terminal/RouteTracker.h"
#include "deorb/core/plan/Planner.h"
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

  // The module has work waiting that is too expensive to do inside an
  // accelerated frame. The adapter's warp schedule must come out of
  // acceleration while this is true.
  bool needsQuietFrame() const { return planRebuildPending_ || quietFramesHeld_ > 0; }

  // What the simulation's clock is running at, told to the module by whoever
  // owns that clock. One is real time.
  //
  // The module needs it for one thing only: to know whether a frame is safe to
  // do expensive work in. The step length cannot answer that, because the step
  // that has already happened says nothing about the one the work will make
  // long - and in a headless run, where frames come at thousands a second, the
  // step is short at every acceleration. This is a plain number, so the core
  // stays free of the simulator.
  void setTimeAcceleration(double warp) { timeAcceleration_ = warp; }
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
  // exhaustVelocity is optional and only used to predict the mass AFTER the
  // burn, for the plan built the moment the burn is solved. Zero means unknown
  // and the prediction falls back to the current mass.
  void setDeorbitBudget(double deltaV, double burnAcceleration,
                        double exhaustVelocity = 0.0);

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

  // The whole flight as planned at engagement, from wherever the vehicle was to
  // wheel stop.
  //
  // NOTHING READS THIS TO MAKE A DECISION. It is computed, published and
  // recorded so that the planner can be checked against flights before it is
  // ever allowed to steer - which is exactly what the approach-during-entry
  // attempt of 2026-08-28 lacked, and why it cost four grid runs to discover
  // that its premise was wrong.
  const plan::FlightPlan &flightPlan() const { return flightPlan_; }

  // Where the vehicle stands relative to the capture zone, right now.
  //
  // Recomputed every cycle from the CURRENT position, heading and speed, which
  // costs 6.3 us - unlike choosing the aim, which sweeps ninety thousand cells
  // and takes 574 ms and is therefore done once at engagement.
  //
  // This is a measurement and not yet a decision: step 6 makes the handover
  // fire on it. Recorded from the first flight so that when the handover does
  // move onto it there is already a history of what it would have said.
  // THE ROUTE, for the MFD to draw and the recorder to keep.
  //
  // The owner's requirement of 2026-08-31: what is drawn must be the path the
  // autopilot actually plans to fly, not a decorative circle nobody intends to
  // use. So the route is published rather than reconstructed by anyone.
  const plan::Route &route() const { return route_; }
  const terminal::RouteTrackerState &routeTracking() const { return routeTracking_; }
  const terminal::RouteEnergyState &routeEnergy() const { return routeEnergy_; }
  const plan::RouteBuilder &routeBuilder() const { return routeBuilder_; }

  const plan::CaptureWindow &zoneWindow() const { return zoneWindow_; }
  bool inCaptureZone() const { return zoneMember_; }

 private:
  PlanetModel planet_;
  Target target_;
  VehicleProfile profile_;
  nav::NavSolution nav_;

  // Builds the flight plan from a state, hands its aim line to the guidance,
  // and appends what it decided to the approach report. Called at engagement,
  // and again the moment a deorbit burn ends - see the definition for why the
  // second call is not the re-planning this design deliberately does without.
  void buildPlan(const VehicleState &state);

  // Chooses the route once, when the attitude becomes free, then re-solves the
  // join every cycle and hands the guidance the answers. What is frozen and
  // what is not is set out in doc/taem-route-plan.md.
  void updateRoute(const VehicleState &state, double dt);
  double interfaceSpeed() const;

  // Whether the plan has been remade at the entry interface. A flight that
  // engages already inside the atmosphere sets it on its first entry cycle and
  // plans once more from there, which costs one search and changes nothing,
  // rather than carrying a special case for it.
  bool planAnchoredAtEntry_ = false;

  // Expensive work is waiting for a frame small enough to do it in. The warp
  // schedule reads needsQuietFrame() and comes out of acceleration until this
  // clears; see the comment at the entry-start rebuild for the flight that
  // forced it.
  bool planRebuildPending_ = false;
  double exhaustVelocity_ = 0.0;
  bool burnPlanPending_ = false;

  // Frames still to be held quiet AFTER the work is finished.
  //
  // Closing the way into an expensive frame is only half of it. Orbiter applies
  // an acceleration change to the frame already in progress, so restoring the
  // acceleration in the same frame that did the work charges that work's wall
  // clock at the restored rate. Measured on Habana, 2026-08-31, with the
  // entry gate already in place: the log reads 500 -> 1, then the work, then
  // 1 -> 200 one hundred and thirty-one milliseconds later, and the simulated
  // time jumped 26.27 s - which is 0.132 s times two hundred.
  int quietFramesHeld_ = 0;
  double timeAcceleration_ = 1.0;

  // The zone, configured once at engagement because it is a property of the
  // runway and the vehicle and nothing that happens in flight changes it.
  // The route machinery. The builder chooses and re-solves, the tracker turns
  // the route into a bank and the energy channel into an attitude and a brake.
  plan::RouteBuilder routeBuilder_;
  terminal::RouteTracker routeTracker_;
  terminal::RouteEnergy routeEnergyLoop_;
  plan::Route route_;
  terminal::RouteTrackerState routeTracking_;
  terminal::RouteEnergyState routeEnergy_;

  // Chosen once, at the moment the attitude becomes free. Everything after that
  // is a re-solve of the join alone - see doc/taem-route-plan.md.
  bool routeChosen_ = false;

  // Simulated seconds since the join was last re-solved.
  //
  // Not every frame. The re-solve costs 0.19 ms, which sounded like nothing
  // until it was measured against a headless frame of four hundredths of a
  // millisecond - it made the frame an order of magnitude longer, the warp
  // schedule's frame-rate estimate lagged the drop, and the delivered step went
  // to 0.241 s at eight kilometres against an air ceiling of 0.167. The join
  // moves metres per second, so solving it twice a second is ample.
  double sinceJoinSolve_ = 0.0;
  double sinceRechoose_ = 0.0;

  plan::CaptureZone zone_;
  plan::CaptureWindow zoneWindow_;
  bool zoneMember_ = false;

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

  plan::FlightPlan flightPlan_;

  // No wind model yet. Stated as an object rather than as a zero so that the
  // day a real one arrives it is one assignment and not a rewrite of the
  // scoring.
  nav::NoWind wind_;

  // Chooses among the four approaches and applies the result: the target for
  // the runway end, the circle side for the terminal guidance. Safe to call
  // every cycle; the terminal refuses a swap once it is committed to a turn.
  void selectApproach(const VehicleState &state);

  // Altitude the entry's reference says the vehicle will reach the terminal
  // interface at. Kept for the display, which otherwise has no way to show why
  // the terminal range moved.
  double terminalInterfaceAltitude_ = 0.0;
  std::string status_ = "DISENGAGED";
};

}  // namespace deorb

#endif  // DEORB_CORE_AUTOPILOT_H

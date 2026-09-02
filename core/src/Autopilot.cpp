#include "deorb/core/Autopilot.h"

#include <algorithm>
#include <cmath>

#include <cstdio>
#include <utility>
#include <vector>

#include "deorb/core/plan/TerminalChain.h"

namespace deorb {

namespace {

// How long before ignition the burn solution is placed, so there is time to
// turn the vehicle retrograde and settle it there.
constexpr double kIgnitionLead = 300.0;  // [s]

// How often the join distance is re-solved, in SIMULATED seconds.
//
// Not every frame, and the reason is a measurement rather than a preference.
// The re-solve costs 0.19 ms of wall clock, which is nothing beside a rendered
// frame and everything beside a headless one: the frames it was added to were
// four hundredths of a millisecond long, so it made each of them an order of
// magnitude longer. The warp schedule sizes the acceleration as target step
// times frame rate and estimates that rate with a lagging average, so it went
// on commanding five hundred while the delivered step climbed to 0.241 s at
// eight kilometres - against an air ceiling of 0.167 and a roll loop measured
// to break at 0.10.
//
// The join moves at metres per second. Twice a second is ample and costs four
// hundred times less.
constexpr double kJoinSolveInterval = 0.5;  // [s]

// How often the DISCRETE choices may be reopened while no route closes, and by
// how much a challenger must beat the standing plan to take its place.
//
// Not every cycle. Reopening them every cycle is what made the vehicle circle:
// with the vehicle near the approach axis the two mirror-image candidates - the
// same route turning left and turning right - have almost exactly the same
// length, so the argmin alternated between them from one frame to the next. The
// plan LOOKED unchanged, because a mirror image of the same length draws the
// same picture and reports the same track, while the first turn direction and
// with it the whole commanded bank flipped sign every few seconds. Measured on
// the flight of 2026-09-01: the feed forward sat on +/- 30 degrees and reversed
// about every five seconds for the entire descent, and the vehicle rolled with
// it and flew a circle.
//
// The margin is what stops two candidates of equal merit trading places. It is
// in units of band position, which is the same quantity the selection scores.
constexpr double kRechooseInterval = 15.0;  // [s]
constexpr double kRechooseMargin = 0.25;

// Where in its band the selection wants the requirement to sit. The same number
// RouteBuilder and RouteEnergy state; it is compared against here so that
// "better" means the same thing in all three.
constexpr double kSelectionTarget = 0.30;

// How much worse in band position the half-second join re-solve may leave the
// plan. Small and not zero: the join moves continuously and a strict rule would
// refuse the noise floor along with the mistakes.
constexpr double kJoinAcceptMargin = 0.05;

// Below this ALTITUDE the PLAN IS THE PLAN. The owner's rule of
// 2026-09-02, stated after a rebuild replaced a 24.7 km route with a 15.7 km
// one at 4.7 km of height with the vehicle established on the final turn:
// past five kilometres it is too late to go flying someone else's plan. The
// join may still slide - that is the same plan absorbing an energy error - but
// the discrete choices stay what they are to the wheels.
constexpr double kPlanLockHeight = 5000.0;  // [m] of altitude, owner's number

// The acceleration at which the module is willing to do expensive work.
//
// One, and there is nothing to tune. At an acceleration of one a frame that
// takes half a second of wall clock is half a second of simulated time, which
// no part of this flight notices. At two hundred the same frame is a hundred
// simulated seconds, and Orbiter's rotational integration does not survive it.
constexpr double kQuietWarp = 1.0;

// And the step already taken, which is the evidence that the acceleration was
// in force for a whole frame rather than merely requested during one.
constexpr double kQuietStep = 0.5;  // [s]

// Pointing tolerance for the burn, from the burn search's own convergence.
//
// The search stops when the predicted range is within a thousandth of what it
// wanted, so a burn that delivers within a thousandth of its magnitude along
// the intended direction is inside what the targeting could resolve anyway. A
// pointing error of theta delivers cos theta of it, so acos of one minus a
// thousandth is the angle at which pointing better stops meaning anything.
const double kPointingTolerance = std::acos(1.0 - 0.001);  // about 2.6 deg

}  // namespace

Autopilot::Autopilot() = default;
Autopilot::~Autopilot() = default;

void Autopilot::setPlanet(const PlanetModel &planet) { planet_ = planet; }
void Autopilot::setTarget(const Target &target) { target_ = target; }

void Autopilot::setRunway(const nav::Runway &runway, int preferredEnd) {
  // A DIFFERENT RUNWAY INVALIDATES ANY STANDING ROUTE, at the moment it is
  // nominated rather than at the next engagement: the route's plane, its
  // thresholds and its bands all belong to the runway it was built for. This
  // is what lets a re-engagement keep a still-good route - the wipe happens
  // here exactly when the reason for it happens, so engage() no longer has to
  // assume the worst.
  const bool changed =
      runway.valid != runway_.valid ||
      std::fabs(runway.end[0].lat - runway_.end[0].lat) > 1e-9 ||
      std::fabs(runway.end[0].lon - runway_.end[0].lon) > 1e-9 ||
      std::fabs(runway.end[1].lat - runway_.end[1].lat) > 1e-9 ||
      std::fabs(runway.end[1].lon - runway_.end[1].lon) > 1e-9 ||
      preferredEnd != preferredEnd_;
  if (changed) {
    route_ = plan::Route{};
    routeTracking_ = terminal::RouteTrackerState{};
    routeEnergy_ = terminal::RouteEnergyState{};
    routeChosen_ = false;
  }
  runway_ = runway;
  preferredEnd_ = preferredEnd;
  haveRunway_ = runway.valid;
  // Nominating a runway is the pilot asking for the question to be answered
  // again, which is the one thing that reopens it.
  approachLocked_ = false;
  approach_ = terminal::ApproachOption{};
}

void Autopilot::selectApproach(const VehicleState &state) {
  // Chosen once, then flown. The choice is not revisited.
  //
  // Re-scoring it every cycle was tried and is worse than any single wrong
  // choice it could correct. The scoring runs against an energy margin that
  // moves continuously, so when two approaches are close the margin's own
  // motion decides between them, and each change of mind is not a preference
  // but a manoeuvre: a reversal at the bank limit, and another to change back.
  //
  // Measured on 2026-08-25. Re-scored freely, the vehicle reversed at forty
  // seven degrees at t=40 and at minus forty six at t=160, throwing its
  // crossrange from plus sixteen kilometres to minus nineteen and back on a
  // nine minute flight. With a hysteresis band it still crossed the centreline
  // once, at t=173, and turned that approach into a wide overshoot. A band wide
  // enough to prevent that is a band wide enough that the choice never changes,
  // which is this.
  //
  // The energy the choice is made against only falls, and every approach costs
  // energy to abandon, so a later re-evaluation is systematically comparing a
  // path already half flown against one that has not been paid for. Committing
  // is not a simplification; it is the correct reading of the problem.
  if (approachLocked_) return;
  if (!haveRunway_ || !terminal_) return;

  const terminal::HacGeometry hac = terminal_->hacGeometry();
  if (!hac.valid()) return;

  selector_.configure(profile_, planet_, hac);

  approachOptions_.clear();
  const terminal::ApproachOption best =
      selector_.select(runway_, state, wind_, &approachOptions_, preferredEnd_);
  if (!best.target.valid) return;

  approach_ = best;
  target_ = approach_.target;
  terminal_->setApproachSide(approach_.hacSide);
  approachLocked_ = true;

  // Every candidate, with what it costs and why. The choice is made once and
  // then flown for the rest of the descent, so if it is the wrong one there is
  // no later evidence of what the alternatives were. Reasoning about them from
  // outside failed repeatedly during 2026-08-25: three separate accounts of why
  // a particular end had been chosen were all wrong, because each rebuilt the
  // runway frame by hand and got it slightly different.
  // APPENDED, never cleared. The consumer reads this by an index it keeps
  // across frames - see the drain in System::step - so clearing it here left
  // that index past the end and silenced the report for the rest of the
  // flight. These four candidate lines, which are the whole reason the report
  // exists, appear in none of the eight flight logs of 2026-08-31: grep for
  // "side +" returns nothing. A flag was replaced by a count earlier precisely
  // so that later appends would be logged, and this clear defeated it.
  for (const terminal::ApproachOption &o : approachOptions_) {
    char line[256];
    std::snprintf(line, sizeof(line),
                  "end %d side %+d: range %.0f km, turn %.0f deg, need %.0f m, have %+.0f m, "
                  "corridor %.0f m, cost %.3f%s%s",
                  o.runwayEnd, o.hacSide, o.requiredRange / 1000.0,
                  o.turnAngle * 180.0 / 3.14159265358979323846, o.requiredEnergy,
                  o.energyMargin, o.corridorHalfWidth, o.cost,
                  o.feasible ? "" : " REJECTED: ", o.feasible ? "" : o.rejection);
    approachReport_.emplace_back(line);
  }
}
void Autopilot::setProfile(const VehicleProfile &profile) { profile_ = profile; }

void Autopilot::setGuidance(std::unique_ptr<guidance::IGuidance> strategy) {
  guidance_ = std::move(strategy);
}

void Autopilot::setTerminal(std::unique_ptr<terminal::ITerminal> strategy) {
  terminal_ = std::move(strategy);
}

namespace {

// Longest-standing reason first, because with a hundred and eighty ignition
// points the shape of a failure is in which reason dominates, not in any one
// point.
void tally(const std::vector<deorbit::Sample> &samples, std::vector<std::string> &out) {
  std::vector<std::pair<std::string, int> > counts;
  for (const deorbit::Sample &s : samples) {
    if (s.solved && s.candidate.valid && s.rejected[0] == 0) continue;
    const std::string why = s.rejected[0] ? s.rejected : "no trajectory to the interface";
    bool found = false;
    for (std::pair<std::string, int> &c : counts) {
      if (c.first == why) {
        ++c.second;
        found = true;
        break;
      }
    }
    if (!found) counts.push_back(std::make_pair(why, 1));
  }
  std::sort(counts.begin(), counts.end(),
            [](const std::pair<std::string, int> &a, const std::pair<std::string, int> &b) {
              return a.second > b.second;
            });
  char line[160];
  for (const std::pair<std::string, int> &c : counts) {
    std::snprintf(line, sizeof(line), "%d of %d: %s", c.second, static_cast<int>(samples.size()),
                  c.first.c_str());
    out.push_back(line);
  }
}

}  // namespace

void Autopilot::describeBurn(const deorbit::Problem &problem,
                             const std::vector<deorbit::Sample> &samples) {
  burnReport_.clear();
  char line[160];

  std::snprintf(line, sizeof(line), "budget %.0f m/s, interface %.0f km",
                problem.maxDeltaV, problem.entryAltitude / 1000.0);
  burnReport_.push_back(line);

  std::snprintf(line, sizeof(line), "window %.0f to %.0f km, aiming %.0f km (nominal), "
                "crossrange %.0f km",
                problem.minRange / 1000.0, problem.maxRange / 1000.0,
                problem.desiredRange / 1000.0, problem.maxCrossrange / 1000.0);
  burnReport_.push_back(line);

  if (burn_.valid) {
    std::snprintf(line, sizeof(line), "ignition in %.0f s, %.1f m/s, burn %.0f s",
                  burn_.timeToIgnition, burn_.deltaV, burn_.burnDuration);
    burnReport_.push_back(line);
    if (burn_.corridorCaptureAlt > 0.0) {
      // The corridor and where in it the burn landed, so a skip or an overload
      // can be read off the log instead of reconstructed from the wreck.
      std::snprintf(line, sizeof(line),
                    "corridor %.1f to %.1f km, perigee %.1f km, pass %.0f%% of capture",
                    burn_.corridorLoadAlt / 1000.0, burn_.corridorCaptureAlt / 1000.0,
                    burn_.perigeeAltitude / 1000.0,
                    burn_.passEnergyNeeded > 0.0
                        ? 100.0 * burn_.passEnergyModel / burn_.passEnergyNeeded
                        : 0.0);
      burnReport_.push_back(line);
    }
    std::snprintf(line, sizeof(line), "interface at %.0f s, fpa %.2f deg, %.0f m/s",
                  burn_.timeToEntry, burn_.entryFpa * 180.0 / 3.14159265358979323846,
                  burn_.entrySpeed);
    burnReport_.push_back(line);
    std::snprintf(line, sizeof(line), "then %.0f km to fly, %.0f km crossrange",
                  burn_.entryRange / 1000.0, burn_.entryCrossrange / 1000.0);
    burnReport_.push_back(line);
    return;
  }

  tally(samples, burnReport_);
}

bool Autopilot::engage(const VehicleState &state) {
  engaged_ = false;
  phase_ = Phase::Standby;
  // A new engagement is a new flight, so the approach is open again until the
  // terminal handover closes it.
  approachLocked_ = false;
  approach_ = terminal::ApproachOption{};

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
  terminalInterfaceAltitude_ = 0.0;

  // The capture zone: where the entry is allowed to end. Configured once,
  // because it is a property of the runway, the vehicle and the limits, and
  // nothing that happens during the flight changes any of the three.
  zone_ = plan::CaptureZone{};
  zoneWindow_ = plan::CaptureWindow{};
  zoneMember_ = false;

  // A RE-ENGAGEMENT KEEPS A ROUTE THAT IS STILL GOOD. The owner's decision of
  // 2026-09-02, made after the Cape Canaveral flight: the map fooled him into
  // cycling the autopilot on the final turn, and the unconditional wipe here
  // threw away an established, actively-tracked approach and built a fresh one
  // under the vehicle. If the standing route is valid, the vehicle is below
  // the terminal interface, and the target has not changed, the plan survives
  // the toggle; everything else about the engagement still resets. A stale or
  // irrelevant route - different target, vehicle back above the interface -
  // is wiped as before.
  const bool keepRoute = route_.valid && routeChosen_ &&
                         state.groundSpeed < interfaceSpeed() &&
                         (preferredEnd_ < 0 || route_.runwayEnd == preferredEnd_);
  if (!keepRoute) {
    route_ = plan::Route{};
    routeTracking_ = terminal::RouteTrackerState{};
    routeEnergy_ = terminal::RouteEnergyState{};
    routeChosen_ = false;
  }
  planRebuildPending_ = false;
  burnPlanPending_ = false;
  quietFramesHeld_ = 0;
  routeTracker_.configure(profile_, planet_);
  routeEnergyLoop_.configure(profile_, planet_);
  if (haveRunway_) {
    const terminal::HacGeometry hac = terminal_->hacGeometry();
    if (hac.valid()) {
      zone_.configure(profile_, planet_, hac, runway_);
      routeBuilder_.configure(profile_, planet_, profile_.guidance, hac, runway_);
    }
  }

  nav_ = nav::solve(state, target_, planet_);

  planAnchoredAtEntry_ = false;
  buildPlan(state);

  // The burn, if there is a budget for one. Without it the vehicle is taken to
  // be already on its entry trajectory, which is the case the entry-only
  // scenario sets up and the case the harness exercises.
  burn_ = deorbit::Solution{};
  burnAccumulated_ = 0.0;
  burnLastCommanded_ = 0.0;
  burnLastStep_ = 0.0;
  burnComplete_ = deorbitBudget_ <= 0.0;
  engageTime_ = state.time;

  if (deorbitBudget_ > 0.0) {
    deorbit::Problem &problem = burnProblem_;
    problem = deorbit::Problem{};
    problem.planet = planet_;
    problem.target = target_;
    problem.entryAltitude = guidance_->entryInterfaceAltitude(state.mass);
    problem.maxDeltaV = deorbitBudget_;
    problem.burnAcceleration = burnAcceleration_;

    // The vehicle has to be pointing retrograde before it can burn, and at
    // engagement it is pointing wherever the flight left it. Five minutes of
    // lead, which is the project owner's call and which the vehicle's own
    // profile says is ample: at the profile's rotation rate that is more than a
    // thousand degrees of turn against the hundred and eighty a reversal needs.
    problem.minLeadTime = kIgnitionLead;

    // The acceptance window is the entry guidance's own footprint, asked for
    // rather than assumed. This is the whole reason the burn does not have to
    // be clever: the thing that has to fly the entry states in advance what it
    // can fly, and the burn only has to land inside that.
    const guidance::Footprint fp = guidance_->footprint(state);
    problem.minRange = fp.minRange;
    problem.maxRange = fp.maxRange;
    problem.maxCrossrange = fp.usableCrossrange;

    // The interface angle band, from the profile of the vehicle that has to fly
    // through it. Without it the solver buys range with a bigger burn and the
    // entry pays for it half an hour later.
    problem.steepestEntryFpa = profile_.entryFpaSteepest;
    problem.shallowestEntryFpa = profile_.entryFpaShallowest;

    // The vehicle as the capture corridor needs it: the air the entry attitude
    // presents per kilogram, and the load the airframe may take. Hypersonic,
    // at the entry attitude - the corridor is about the pass, and the pass is
    // flown at forty degrees whatever else happens.
    if (state.mass > 0.0 && profile_.referenceArea > 0.0) {
      const double cd = profile_.aero.drag(25.0, profile_.entryAoa);
      const double cl = profile_.aero.lift(25.0, profile_.entryAoa);
      problem.dragAreaOverMass = profile_.referenceArea * cd / state.mass;
      problem.aeroAreaOverMass =
          profile_.referenceArea * std::sqrt(cd * cd + cl * cl) / state.mass;
      problem.maxLoadFactor = profile_.maxLoadFactor;
    }
    // Aim at the range the profile flies at its own scale, not at the midpoint
    // between the extremes it can be stretched to. The window stays the window;
    // only what targeting aims at inside it changes.
    problem.desiredRange = fp.nominalRange > 0.0 ? fp.nominalRange
                                                 : 0.5 * (fp.minRange + fp.maxRange);

    nav::StateVector fixed;
    fixed.position = state.position;
    fixed.velocity = state.groundVelocity;

    std::vector<deorbit::Sample> samples;
    burn_ = deorbit::solve(fixed, problem, &samples);
    describeBurn(problem, samples);

    if (!burn_.valid) {
      status_ = std::string("DEORBIT: ") + burn_.failure;
      return false;
    }
    phase_ = Phase::DeorbitCoast;
    engaged_ = true;
    burnCountdown_ = burn_.timeToIgnition;
    burnRemaining_ = burn_.deltaV;
    status_ = "DEORBIT: solved";

    // THE PLAN, AS SOON AS THE BURN IS SOLVED.
    //
    // The owner's requirement of 2026-09-01, and it is the right moment: the
    // burn solution already states where and how fast the vehicle will reach
    // the entry interface, so the descent can be planned from there rather than
    // from the orbit it is still in. Planning from the orbit is what the
    // engagement call does and it plans a trajectory the vehicle will never
    // fly - between engagement and the interface it follows its orbit for
    // thousands of kilometres.
    //
    // The state below is the PREDICTED interface state, not a measurement. Only
    // the scalars the planner reads are overwritten; mass, the vectors and
    // everything else stay the vehicle's own, because the planner does not use
    // them and inventing them would be worse than leaving them.
    //
    // The burn-end call remains, and is not redundant: it replans from the
    // trajectory the burn ACTUALLY produced, which differs from this prediction
    // by whatever the burn execution missed by.
    {
      const double sound = planet_.speedOfSoundSL > 0.0 ? planet_.speedOfSoundSL : 340.0;
      VehicleState atInterface = state;
      atInterface.lat = burn_.entryLat;
      atInterface.lon = burn_.entryLon;
      atInterface.heading = burn_.entryHeading;
      atInterface.fpa = burn_.entryFpa;
      atInterface.groundSpeed = burn_.entrySpeed;
      atInterface.airspeed = burn_.entrySpeed;
      atInterface.altitude = problem.entryAltitude;
      atInterface.radius = planet_.meanRadius + problem.entryAltitude;
      atInterface.mach = burn_.entrySpeed / sound;

      // AND THE MASS THE VEHICLE WILL HAVE, not the one it has. The planner
      // reads mass - the entry chain is priced with it and the drag profile's
      // reference is set from it - so leaving the pre-burn value here priced
      // the entry for a vehicle still carrying the propellant it is about to
      // spend. The rocket equation is the whole correction and it costs
      // nothing. Found by the review of 2026-09-01.
      if (exhaustVelocity_ > 0.0 && burn_.deltaV > 0.0) {
        atInterface.mass = state.mass * std::exp(-burn_.deltaV / exhaustVelocity_);
      }
      buildPlan(atInterface);
    }
    return true;
  }

  guidance_->reset(state, nav_);
  phase_ = guidance_->phase();

  // Engaged at or below the terminal interface, nothing ever initialises the
  // terminal strategy.
  //
  // update() resets it in one place only, inside the branch guarded by the phase
  // being an ENTRY phase, and that guard is useless here for the reason the
  // block below this one gives: freshly reset, the entry guidance answers
  // Preentry whatever the vehicle is doing, because it has not yet seen any
  // drag. So the guard is always TRUE at engagement and the handover test inside
  // it is what never fires. (This paragraph used to say the guidance answers
  // Taem and the guard is false - the opposite of the block twenty lines down,
  // and the wrong one of the two.) Either way the terminal strategy runs having
  // never been told where the vehicle is. Its leg stays whatever it was constructed
  // with, which is the acquisition leg, and the acquisition leg promptly decides
  // to fly a circle.
  //
  // Measured on 2026-08-26: placed ten kilometres from the threshold, on the
  // centreline, pointing at the runway at two hundred metres per second, the
  // vehicle went into HAC TURN and published a reference altitude of 11934 m
  // for a vehicle at 2925. It flew a circuit of a circle it was standing inside.
  //
  // This is not a corner of the test rig. It is what happens to any pilot who
  // lines the vehicle up by hand and then presses the button.
  // On the STATE, not on the phase the entry guidance reports about itself.
  //
  // Freshly reset, that guidance answers Preentry - which is an entry phase -
  // whatever the vehicle is actually doing, because it has not yet seen any
  // drag. Testing it therefore always says "still entering", and a vehicle
  // engaged on the final approach is handed to entry guidance that has nothing
  // to do while the terminal strategy is never initialised at all.
  //
  // The two conditions here are the same two the entry guidance's own handover
  // uses, without its started_ guard: below the terminal velocity, or with less
  // range left than the terminal phase consumes.
  const double terminalRange = terminal_->consumedRange();
  const bool pastInterface = state.groundSpeed <= interfaceSpeed() ||
                             (terminalRange > 0.0 && nav_.rangeToGo <= terminalRange);
  if (pastInterface && terminal_) {
    selectApproach(state);
    terminal_->reset(state, nav_, target_);
    phase_ = terminal_->phase();
    status_ = "TERMINAL";
  }

  engaged_ = true;
  return true;
}

void Autopilot::setDeorbitBudget(double deltaV, double burnAcceleration,
                                 double exhaustVelocity) {
  deorbitBudget_ = std::max(deltaV, 0.0);
  burnAcceleration_ = std::max(burnAcceleration, 0.0);
  exhaustVelocity_ = std::max(exhaustVelocity, 0.0);
}

// The burn, from ignition to cutoff.
//
// Attitude first: the vehicle points its thrust retrograde and holds there
// through the coast as well as through the burn, because arriving at ignition
// still turning would spend the first seconds of the burn pointing somewhere
// else. The direction is recomputed every cycle from the current velocity
// rather than frozen at the solution, so a burn long enough to rotate the
// velocity vector follows it round.
//
// Cutoff is on accumulated delta-v rather than on elapsed time. Burn time
// depends on the mass, which is falling as the propellant goes, and a burn
// timed rather than integrated is a burn that misses by the mass error.
namespace {

// The attitude a commanded angle of attack and bank actually mean.
//
// This is the conversion that was missing, and its absence is why the vehicle
// tumbled. An angle of attack fixes the angle between the nose and the airflow;
// it leaves the vehicle free to be rolled anywhere around the airflow, so it is
// one number short of an attitude. A controller given only the angle can settle
// on a different attitude every cycle, all of them satisfying the command.
//
// Two vectors settle it. Take the airflow, take the local vertical, and remove
// from the vertical whatever lies along the airflow: that leaves the direction
// lift points in at zero bank. Roll it about the airflow by the commanded bank
// and it is the direction lift points in now. The nose is the airflow pitched
// up towards it by the angle of attack, and the vehicle's own up is the lift
// direction pitched by the same angle, which keeps the two perpendicular by
// construction rather than by a later correction.
void aerodynamicAttitude(const VehicleState &state, double aoa, double bank, Command &command) {
  const Vec3 flow = norm(state.airVelocity) > 1.0 ? state.airVelocity : state.groundVelocity;
  const double speed = norm(flow);
  if (speed < 1.0) return;

  const Vec3 along = flow * (1.0 / speed);
  const Vec3 vertical = unit(state.position);

  Vec3 levelLift = vertical - along * dot(vertical, along);
  if (norm(levelLift) < 1e-6) return;
  levelLift = unit(levelLift);

  // Right wing direction, completing the triad. In this frame, which is an
  // ordinary right handed Cartesian with the pole on z, the along-cross-up
  // product points to the right of the flight path, so a positive bank rolls
  // the lift vector towards it, which is right wing down as Types.h defines it.
  const Vec3 right = cross(along, levelLift);

  const Vec3 liftDirection = levelLift * std::cos(bank) + right * std::sin(bank);

  command.attitudeNose = along * std::cos(aoa) + liftDirection * std::sin(aoa);
  command.attitudeUp = liftDirection * std::cos(aoa) - along * std::sin(aoa);
  command.attitudeValid = true;
}

// A second axis to go with a commanded nose direction.
//
// Any direction perpendicular to the nose will do, so the choice is made once
// and made the same way every cycle: take the local vertical, remove whatever
// part of it lies along the nose, and use what is left. Choosing it afresh from
// something that moves would rotate the vehicle about its own nose for no
// reason, which is a slow roll the guidance never asked for.
Vec3 attitudeUpFrom(const Vec3 &nose, const Vec3 &position) {
  const Vec3 vertical = unit(position);
  Vec3 up = vertical - nose * dot(vertical, nose);
  if (norm(up) < 1e-6) {
    // Nose along the vertical, so the vertical says nothing. Any perpendicular
    // is as good as any other; take one that is guaranteed not to be parallel.
    const Vec3 fallback{nose.z, nose.x, nose.y};
    up = fallback - nose * dot(fallback, nose);
  }
  return unit(up);
}

}  // namespace

bool Autopilot::updateDeorbit(const VehicleState &state, double dt, Command &command) {
  if (burnComplete_) return false;

  // Retrograde against the INERTIAL velocity, not the planet-fixed one.
  //
  // The solver takes the state inertial, propagates a Kepler orbit and subtracts
  // the burn from the inertial velocity, because an orbit is only an orbit in a
  // frame that does not turn. Pointing the engine along the planet-fixed
  // retrograde instead would burn several degrees off what was solved: at two
  // hundred kilometres the surface carries about four hundred metres per second
  // against seven and a half thousand, which is three degrees of direction, and
  // the burn would then not be the burn the entry was aimed with.
  //
  // Written in the planet-fixed basis all the same, because that is the basis
  // the adapter resolves a direction in. Only the vector changes, not the frame
  // it is expressed in.
  const Vec3 carried{-planet_.rotationRate * state.position.y,
                     planet_.rotationRate * state.position.x, 0.0};
  const Vec3 inertialVelocity = state.groundVelocity + carried;
  const double speed = norm(inertialVelocity);
  if (speed > 1e-6) {
    command.thrustAxis = inertialVelocity * (-1.0 / speed);
    command.thrustAxisValid = true;
    command.thrustAxisTolerance = kPointingTolerance;

    // In vacuum a large attitude error is a SLEW: the command has moved and the
    // vehicle is on its way to it. There is no steady moment out here for an
    // integral to be the memory of, so one that collects across a hundred and
    // eighty degrees arrives carrying all of it. Every other phase flies in air,
    // where a large error means the vehicle is losing against a moment it must
    // keep fighting.
    command.attitudeErrorIsSlew = true;

    // The whole attitude, not just the thrust axis. Roll about the engine axis
    // does not change where the engine points, but leaving it unstated leaves
    // one degree of freedom with nothing holding it, and nothing holding it is
    // what a slow tumble is.
    command.attitudeNose = command.thrustAxis;
    command.attitudeUp = attitudeUpFrom(command.attitudeNose, state.position);
    command.attitudeValid = true;
  }
  command.aoa = 0.0;
  command.bank = 0.0;
  command.valid = true;

  const double sinceEngage = state.time - engageTime_;
  burnCountdown_ = burn_.timeToIgnition - sinceEngage;
  burnRemaining_ = burn_.deltaV - burnAccumulated_;

  if (phase_ != Phase::DeorbitBurn && sinceEngage < burn_.timeToIgnition) {
    phase_ = Phase::DeorbitCoast;
    command.throttle = 0.0;
    status_ = "DEORBIT: coasting to ignition";
    return true;
  }

  phase_ = Phase::DeorbitBurn;

  burnCountdown_ = 0.0;
  const double remaining = burnRemaining_;
  if (remaining <= 0.0) {
    burnRemaining_ = 0.0;
    command.throttle = 0.0;
    command.thrustAxisValid = false;
    burnComplete_ = true;
    status_ = "DEORBIT: burn complete";

    // THE PLAN, THE INSTANT THE BURN ENDS.
    //
    // The comment above buildPlan has claimed this call since the capture-zone
    // design went in and it was never written, so the only plan in existence
    // between the burn and about 90 km was the one made at engagement, from
    // orbit, before the trajectory the burn creates existed. Asked for by the
    // owner on 2026-09-01: after the burn there must be a plan.
    //
    // This is the cheapest frame in the flight to spend a quarter of a second
    // in. The warp schedule holds x1 through the burn, so the guard below is
    // satisfied by construction here and costs nothing - unlike the Preentry
    // anchoring, which fires at x100 and needs the guard to survive. Kept
    // anyway, because a guard that is only correct while a schedule elsewhere
    // stays the way it is now is not a guard.
    if (timeAcceleration_ <= kQuietWarp && dt <= kQuietStep) {
      buildPlan(state);
    } else {
      // NOT SILENTLY SKIPPED. This fires once, at cutoff, and if the frame is
      // not quiet the plan that corrects for what the burn actually delivered
      // would simply never be built. Asking for a quiet frame makes the warp
      // schedule give one, and the coast branch below builds it then.
      planRebuildPending_ = true;
      burnPlanPending_ = true;
      approachReport_.emplace_back(
          "burn complete on a fast frame; the plan waits for a quiet one");
    }
    return false;
  }

  // Throttle so that this step delivers exactly what is left.
  //
  // The step is sized from the surveyed acceleration and not from the measured
  // one, and that is deliberate. Measured acceleration is the acceleration the
  // engine produced at LAST step's throttle, so once the taper starts the
  // measurement is already reduced, the step is judged smaller than a full one,
  // and the throttle computed from it comes out too high. The taper would then
  // undercut itself on exactly the steps it exists to control.
  //
  // Mass change is not a reason to prefer the measurement: a burn of a few
  // seconds spends tens of kilograms out of tens of tonnes, a tenth of a per
  // cent, which is far below the tolerance the burn was solved to.
  const double step = std::max(dt, 0.0);
  const double perStep = burnAcceleration_ * step;
  command.throttle = (perStep > 0.0 && remaining < perStep) ? remaining / perStep : 1.0;
  command.throttle = std::clamp(command.throttle, 0.0, 1.0);

  // The ledger has to include the step being commanded, not only the steps
  // already flown.
  //
  // Measuring the acceleration says what the engine did LAST step, so a ledger
  // built from measurements alone is permanently one step short and the burn
  // runs one step long. Measured: fifty seven point seven metres per second
  // delivered against fifty three point two solved, and one step at full thrust
  // at the quarter second the simulation was stepping at is three and a half of
  // the four and a half over. Under time acceleration the step is longer and
  // the overshoot grows with it, which is why a burn flown at warp came out
  // worse than one flown at normal rate.
  //
  // So the step being commanded is booked now, from the surveyed acceleration,
  // and the previous step's entry is corrected by what the engine actually
  // turned out to deliver. The engine stays in the loop - one that under
  // delivers still shows up as a burn that does not finish - and the timing is
  // no longer a step behind the decision.
  if (burnLastStep_ > 0.0) {
    burnAccumulated_ += state.thrustAccel * burnLastStep_ - burnLastCommanded_;
  }
  const double commanded = command.throttle * burnAcceleration_ * step;
  burnAccumulated_ += commanded;
  burnLastCommanded_ = commanded;
  burnLastStep_ = step;
  status_ = "DEORBIT: burning";
  return true;
}

void Autopilot::disengage() {
  engaged_ = false;
  phase_ = Phase::Standby;
  status_ = "DISENGAGED";

  // THE QUIET-FRAME REQUESTS GO WITH IT. planRebuildPending_ is what the warp
  // schedule reads to pin the acceleration at one, and it was cleared only by
  // the rebuild that consumed it - so a flight that left the entry branch with
  // the flag set (handover on the same frame that raised it, or a disengage in
  // between) pinned the schedule at x1 for the rest of the session, and a
  // headless run crawled at real time from that point. Found by the review of
  // 2026-09-01.
  planRebuildPending_ = false;
  burnPlanPending_ = false;
  quietFramesHeld_ = 0;
}

double Autopilot::interfaceSpeed() const {
  // The ONE conversion of taem_mach to a speed, identical to
  // DragProfile::taemSpeed(): sea-level sound, so the interface is the same
  // boundary everywhere it is tested. Until 2026-09-01 this gate and the
  // engage-time interface test used Orbiter's true Mach while the guidance's
  // handover used the sea-level conversion, which at the interface altitude
  // put the two about 0.15 Mach apart: the terminal phase could take over
  // while the route was still forbidden to command. Found by the review.
  const double sound = planet_.speedOfSoundSL > 0.0 ? planet_.speedOfSoundSL : 340.0;
  return profile_.guidance.taemMach * sound;
}

void Autopilot::updateRoute(const VehicleState &state, double dt) {
  // THE ROUTE, from the moment the attitude stops being thermal protection.
  //
  // Above the hold Mach there is nothing here to do: the bank is the drag
  // loop's only lever and the attitude is not the guidance's to spend, which is
  // the owner's hard limit. Below it the levers change hands, and this is where
  // that happens.
  if (!routeBuilder_.ready() || !guidance_) return;
  const double taemMach = profile_.guidance.taemMach;
  if (!(taemMach > 0.0) || state.groundSpeed >= interfaceSpeed()) {
    if (guidance_) guidance_->setRouteCommand(false, 0.0, 0.0, 0.0, 0.0);
    return;
  }

  // CHOSEN ONCE. The discrete part - which end, which side of it, which way the
  // first turn goes - is decided here and never again, because re-choosing it
  // mid-flight is what the old machinery did and why the vehicle swung between
  // plans and crossed the approach axis twice on the flight that began this
  // rewrite.
  // AND CHOSEN AGAIN, WHOLE, WHILE NOTHING CLOSES.
  //
  // The owner's rule of 2026-09-01: if there is no admissible route, keep
  // recomputing - one may appear. Freezing the discrete choices exists to stop
  // the vehicle swinging between plans, and there is no plan to protect while
  // none of them closes. So the freeze only takes hold once a route is
  // admissible; until then the end, the side and the turn direction are open
  // every cycle, and the moment the state moves far enough for one to close,
  // the vehicle takes it.
  // REOPENING THE DISCRETE CHOICES, on a clock and against a margin.
  //
  // The owner's rule of 2026-09-01 stands: while nothing closes, keep looking,
  // because a route may appear. What does not stand is doing it every frame.
  // See kRechooseInterval for what that cost.
  //
  // AND A PLAN IS NEVER REPLACED BY A WORSE ONE. The owner's rule, stated on
  // 2026-09-01 after watching a vehicle that was holding a straight final under
  // an energy shortfall get replanned onto a circle: whatever is standing, the
  // challenger has to be better, and being merely different is not better.
  //
  // Two locks, then a comparison.
  //
  // The first lock is the final approach. Once the vehicle is tracking the last
  // leg, or is nearer the threshold than the join floor the planner is allowed
  // to offer, there is no plan left to choose between - the terminal machinery
  // owns the glide slope, the flare and the rollout from there, and every
  // candidate the builder can still produce has to fly out past the vehicle and
  // come back. That is where the circle came from.
  //
  // The second is the comparison itself, and it is one-sided. An admissible
  // route replaces an inadmissible one because closing the band is a real
  // improvement and not a matter of degree. Otherwise the challenger must beat
  // the standing plan by kRechooseMargin, and if it does not, the standing plan
  // keeps flying however bad it is - a bad plan held is still better than two
  // bad plans traded, because trading them reverses the bank.
  const bool onFinal = routeTracking_.valid && routeTracking_.onFinalTurn;
  //
  // MEASURED ALONG THE ROUTE, not to the threshold. rangeToGo is a ground
  // distance and knows nothing about height or about where the vehicle is in
  // its own plan: a vehicle overflying the field at ten kilometres has a
  // rangeToGo of nearly zero and is not on any final approach. Locking on that
  // would freeze the plan in the one situation where it most needs to change.
  // What says the vehicle is nearly home is how much of ITS ROUTE is left.
  const bool insideTheJoin = routeTracking_.valid && routeTracking_.remaining > 0.0 &&
                             routeTracking_.remaining <= route_.joinDistance;

  // ALTITUDE, not height above the runway - the owner's own unit.
  const bool tooLowToSwitch = route_.valid && state.altitude < kPlanLockHeight;

  sinceRechoose_ += dt;
  if (routeChosen_ && !route_.admissible && !onFinal && !insideTheJoin && !tooLowToSwitch &&
      sinceRechoose_ >= kRechooseInterval) {
    sinceRechoose_ = 0.0;
    const plan::Route fresh = routeBuilder_.build(state.lat, state.lon, state.heading,
                                                  state.groundSpeed, state.altitude,
                                                  preferredEnd_);
    const double standing = std::fabs(route_.bandPosition - kSelectionTarget);
    const double challenger = std::fabs(fresh.bandPosition - kSelectionTarget);
    const bool better = fresh.admissible || challenger + kRechooseMargin < standing;
    if (fresh.valid && better) routeChosen_ = false;
  }

  if (!routeChosen_) {
    route_ = routeBuilder_.build(state.lat, state.lon, state.heading, state.groundSpeed,
                                 state.altitude, preferredEnd_);
    if (!route_.valid) return;
    routeChosen_ = true;
    sinceRechoose_ = 0.0;

    char line[192];
    std::snprintf(line, sizeof(line),
                  "route: end %d side %+d turn %+d, join %.1f km, track %.0f km, band %.2f%s",
                  route_.runwayEnd, route_.coneSide, route_.firstTurn,
                  route_.joinDistance / 1000.0, route_.totalLength / 1000.0,
                  route_.bandPosition, route_.admissible ? "" : " - NOT ADMISSIBLE");
    approachReport_.emplace_back(line);
  }

  // RE-SOLVED EVERY CYCLE while the vehicle is still ahead of the final turn.
  // One dimension, one equation, and it is what absorbs the error the vehicle
  // arrives with: surplus pushes the join out, a shortfall pulls it in. Once
  // the vehicle is ON the final turn the circle must stop moving underneath it.
  sinceJoinSolve_ += dt;
  if (!routeTracking_.onFinalTurn && sinceJoinSolve_ >= kJoinSolveInterval) {
    sinceJoinSolve_ = 0.0;
    const plan::Route resolved = routeBuilder_.resolveJoin(
        route_, state.lat, state.lon, state.heading, state.groundSpeed, state.altitude);

    // AND THIS PATH OBEYS THE SAME RULE AS THE REBUILD: never worse.
    //
    // It did not, and that is what broke an established approach on the flight
    // of 2026-09-01. At t=9627.83 the vehicle was on an ADMISSIBLE route, on the
    // straight, tracking the slope. resolveJoin is restricted to the frozen side
    // and turn direction, found nothing admissible within them, fell to its
    // nearest-miss branch which stamps admissible false, and this line took it
    // without comparing anything: join 9539 -> 6500 m, track 10.5 -> 38.7 km,
    // band +0.59 -> -0.70. The rebuild that could have undone it was locked out
    // for another 14.5 seconds, because these two clocks are 30:1 apart and only
    // the slow one was guarded.
    //
    // What this loop is FOR is moving the join to absorb an energy error, and a
    // move that makes the band worse is not that. So: an admissible plan is
    // never replaced by an inadmissible one, and a move that worsens the band
    // beyond the acceptance margin is refused whatever the flags say.
    const bool losesAdmissibility = route_.admissible && !resolved.admissible;
    const bool worseBand = std::fabs(resolved.bandPosition - kSelectionTarget) >
                           std::fabs(route_.bandPosition - kSelectionTarget) + kJoinAcceptMargin;
    if (resolved.valid && !losesAdmissibility && !worseBand) route_ = resolved;
  }

  double px = 0.0, py = 0.0;
  routeBuilder_.toPlane(state.lat, state.lon, px, py);
  routeTracking_ = routeTracker_.update(route_, px, py, state.heading, state.groundSpeed);

  const double g = nav::gravity(planet_, planet_.meanRadius);
  // state.altitude is a HEIGHT above the surface - Orbiter's GetAltitude - so
  // there is no radius to subtract. Subtracting one made this the same fault
  // RouteBuilder carried until earlier today: an energy height of about minus
  // 6357 km handed to the loop that trims attitude and speedbrake.
  const double energyHeight = (state.altitude - runway_.elevation) +
                              state.groundSpeed * state.groundSpeed / (2.0 * g);

  // The attitude the entry's own schedule wants, which this loop trims rather
  // than replaces: the schedule still says where the attitude belongs.
  const guidance::DragProfile *reference = guidance_->dragProfile();
  const double scheduled =
      reference ? reference->aoaAt(state.groundSpeed) : profile_.taemAoa;
  // PRICED FOR THE TRACK THAT IS LEFT, not the track that was. The band
  // stamped at build time is for the whole route; a vehicle that has flown
  // part of it has honestly spent that part's energy, and holding it against
  // the full bill accrued a false deficit of exactly (1 - spendFraction) *
  // tan(slope) per metre flown - 0.255 m/m measured on the Cape Canaveral
  // flight, both amber flips artefacts. The owner: pricing the remainder is
  // the expected behaviour. The re-solve and rechoose comparisons stay
  // consistent, because a challenger is built from the vehicle's own position
  // and its total IS its remainder.
  plan::Route priced = route_;
  if (routeTracking_.valid && routeTracking_.remaining > 0.0 && !route_.pricedAsEntry) {
    routeBuilder_.glideBand(routeTracking_.remaining, priced.dissipationLeast,
                            priced.dissipationMost);
    route_.dissipationLeast = priced.dissipationLeast;
    route_.dissipationMost = priced.dissipationMost;
  }
  routeEnergy_ = routeEnergyLoop_.update(priced, energyHeight, state.mach, scheduled);

  // THE VERDICT IS LIVE, NOT A SOUVENIR. route_.admissible and bandPosition
  // used to be stamped at the moment the plan was accepted and never touched
  // again, and everything downstream compared against that snapshot: the 15 s
  // rechoose gate could never open once a plan had ever been admissible, the
  // no-worse rules measured fresh candidates against a merit figure that did
  // not decay, and rt_adm recorded "admissible" for a plan that had stopped
  // closing - the recording lied at exactly the moment it was needed. Found by
  // the review of 2026-09-01. The energy loop already prices the standing
  // route at the CURRENT energy every cycle; this simply writes that verdict
  // back where every reader looks.
  if (routeEnergy_.valid && !route_.pricedAsEntry) {
    route_.bandPosition = routeEnergy_.bandPosition;
    route_.admissible =
        routeEnergy_.bandPosition >= 0.0 && routeEnergy_.bandPosition <= 1.0;
  }

  if (!routeTracking_.valid) {
    guidance_->setRouteCommand(false, 0.0, 0.0, 0.0, 0.0);
    return;
  }

  // What the entry still has to fly, turns included. The terminal part of the
  // route belongs to the phase after this one, so it is not charged here - the
  // same split the guidance has always made with terminalRange_, but measured
  // along the path rather than along a great circle that charges for no turn.
  const double entryRemaining = std::max(routeTracking_.remaining - route_.terminalLength, 0.0);

  // IN COMMAND, from 2026-09-01.
  //
  // Its first flight was a regression and the route was stood down while three
  // faults underneath it were found and fixed - a log line that cost 11.7 ms
  // and killed a vehicle on final approach, a schedule that let the
  // acceleration reach a thousand where Orbiter stops integrating honestly, and
  // a recording with no route columns at all so none of it could be read. All
  // three are dealt with, and the route now has sixteen columns of its own, so
  // this time a failure can be diagnosed instead of guessed at.
  //
  // ALWAYS, whether or not the plan closes.
  //
  // Admissibility is a REPORT, not a gate. The owner's argument settles it:
  // there are a million inadmissible routes and no reason to prefer any of
  // them to the best one, so when none closes the selection takes the nearest
  // and the vehicle flies that. A gate here was worse than useless - the old
  // lateral laws it fell back to were deleted this morning, so refusing to
  // command left nothing at all flying the vehicle sideways.
  //
  // What admissibility still does is tell the truth about the plan, in the log
  // and in rt_adm, so a flight that could not be closed is known to be one
  // rather than looking like a flight that simply went badly.
  guidance_->setRouteCommand(routeTracking_.valid, routeTracking_.commandedBank,
                             routeEnergy_.aoa, routeEnergy_.speedbrake, entryRemaining);
}

void Autopilot::buildPlan(const VehicleState &state) {
  // The whole flight, planned once per trajectory the vehicle is actually on.
  //
  // This is the step that makes the planner falsifiable before it is allowed to
  // steer. It is recorded beside what the vehicle then does, and every
  // disagreement between the two is evidence.
  //
  // The approach here is PROVISIONAL. The commitment is still made at the
  // handover by selectApproach; this asks the selector for its current opinion
  // purely so the plan has a ground track to be measured along, and takes no
  // lock.
  //
  // Called TWICE on a flight that comes down from orbit, and that is not the
  // re-planning the capture-zone design deliberately does without. The first
  // call, at engagement, plans from an ORBIT: it shows a landing exists and
  // gives the burn something to aim at. The second, the instant the burn ends,
  // plans from the ENTRY TRAJECTORY the burn has just created - which is the
  // first moment at which there is an entry to plan at all.
  //
  // Without the second call the lateral channel is handed a line the vehicle
  // cannot fly. The aim line is the great circle from wherever the plan was
  // made to the aim point; made in orbit, that is not the ground track, because
  // between engagement and the interface the vehicle follows its orbit for
  // thousands of kilometres. MEASURED on the Habana deorbit of 2026-08-30 with
  // the plan made only at engagement: 2601 km off the runway, the corridor law
  // having banked one way for the whole entry against a crosstrack it had no
  // way of closing.
  flightPlan_ = plan::FlightPlan{};
  if (haveRunway_ && guidance_->dragProfile() != nullptr) {
    const terminal::HacGeometry hac = terminal_->hacGeometry();
    if (hac.valid()) {
      selector_.configure(profile_, planet_, hac);
      std::vector<terminal::ApproachOption> options;
      const terminal::ApproachOption provisional =
          selector_.select(runway_, state, wind_, &options, preferredEnd_);
      if (provisional.target.valid) {
        plan::PlanRequest request;
        // The aim search on a grid a FRAME can afford.
        //
        // The default is the resolution the zone was validated at, 301 cells
        // over +-450 km, and it costs 574 ms. That is fine for a tool and ruinous
        // in flight: the replan at the entry interface runs inside one frame, and
        // at a time acceleration of five hundred that frame integrated 303.5
        // SECONDS in a single step. The vehicle went from 93 km holding forty
        // degrees to 56 km tumbling at an angle of attack of 154.7, and every
        // headless failure of the Habana deorbit on 2026-08-30 was that.
        //
        // 121 cells is 7.5 km a cell against 3, and costs a sixth as much. The
        // aim is not sensitive at that scale - it moves 9 km when the width
        // tolerance is changed by a factor of ten - so the resolution buys
        // nothing the flight can use.
        request.aimSearchCells = 121;
        request.state = state;
        request.planet = planet_;
        request.vehicle = profile_;
        request.hac = hac;
        request.reference = *guidance_->dragProfile();
        request.runway = runway_;
        request.runwayEnd = provisional.runwayEnd;
        request.hacSide = provisional.hacSide;
        flightPlan_ = plan::buildFlightPlan(request);

        // And the line goes to the guidance that flies it.
        //
        // This is the join the lateral channel never had: a place to go and a
        // width to hold it within, instead of a heading error to chase. The
        // line is the great circle from here to the aim point, and the corridor
        // is the profile's own lateral_corridor.
        //
        // Handed over only when the plan CLOSED and produced an aim. A refused
        // plan has no destination worth holding, and the deadband is a better
        // answer than a confident line to the wrong place.
        if (flightPlan_.closed && flightPlan_.aim.valid) {
          guidance_->setAimLine(flightPlan_.aim.lat, flightPlan_.aim.lon,
                                flightPlan_.aim.heading, profile_.guidance.lateralCorridor);
        } else {
          guidance_->setAimLine(0.0, 0.0, 0.0, 0.0);
        }

        // What the planner was actually handed, and what the same profile says
        // about itself. Two lines, because the plan reports an entry range a
        // third of the shortest the profile claims it can fly, and the two
        // candidate explanations - wrong inputs, or a wrong integral - are told
        // apart by exactly this.
        {
          guidance::DragProfile probe = *guidance_->dragProfile();
          probe.setFlightCondition(state.mass, profile_.entryAoa,
                                   state.mach > 0.0 ? state.mach : 20.0,
                                   state.groundSpeed);
          const guidance::Footprint fp = probe.footprint(state.groundSpeed, state.radius);
          char line[256];
          std::snprintf(line, sizeof(line),
                        "plan inputs: mass %.0f kg, aoa %.1f deg, mach %.2f, speed %.0f m/s, "
                        "radius %.0f m, scale %.3f",
                        state.mass, profile_.entryAoa * 180.0 / 3.14159265358979323846,
                        state.mach, state.groundSpeed, state.radius, probe.scale());
          approachReport_.emplace_back(line);
          std::snprintf(line, sizeof(line),
                        "plan footprint: short %.0f km, nominal %.0f km, long %.0f km",
                        fp.minRange / 1000.0, fp.nominalRange / 1000.0, fp.maxRange / 1000.0);
          approachReport_.emplace_back(line);

          for (const plan::BoundaryState &b : flightPlan_.boundaries) {
            std::snprintf(line, sizeof(line),
                          "  %-12s range %9.1f km  height %8.0f m  speed %6.0f m/s  "
                          "cross %8.1f km",
                          plan::milestoneName(b.milestone), b.rangeToGo / 1000.0, b.height,
                          b.speed, b.crossTrack / 1000.0);
            approachReport_.emplace_back(line);
          }
        }
      }
    }
  }

}

Command Autopilot::update(const VehicleState &state, double dt) {
  if (quietFramesHeld_ > 0) --quietFramesHeld_;
  nav_ = nav::solve(state, target_, planet_);

  // Where the vehicle stands relative to the capture zone, from the state it is
  // actually in. Measured every cycle at 6.3 us, which is affordable in a way
  // that choosing the aim - ninety thousand cells, 574 ms - is not.
  //
  // Evaluated with no preferred threshold: the question a membership test asks
  // is whether the terminal phase can land from here by ANY approach, and at
  // handover that phase makes its own selection.
  //
  // Nothing acts on this yet. It is published and recorded so that when the
  // handover does move onto it in the next step, there is already a record of
  // what it would have said on flights already flown.
  if (zone_.ready() && state.groundSpeed > 0.0) {
    zoneWindow_ = zone_.windowAt(state.lat, state.lon, state.heading, state.groundSpeed);
    const double height = state.altitude - target_.elevation;
    zoneMember_ = zoneWindow_.open() && height >= zoneWindow_.heightLow &&
                  height <= zoneWindow_.heightHigh;
  }
  if (guidance_) {
    // How far above the zone's height window the vehicle is, for the entry to
    // steer out with the speedbrake. Zero unless a window is open and the
    // vehicle is above its ceiling.
    double excess = 0.0;
    if (zone_.ready() && zoneWindow_.open()) {
      const double height = state.altitude - target_.elevation;
      excess = std::max(height - zoneWindow_.heightHigh, 0.0);
    }
    guidance_->setCaptureZone(zone_.ready(), zoneMember_, excess);
  }

  Command command;
  if (!engaged_) return command;

  // A status line has to state the state, every step, or it states the last
  // thing that happened to write it.
  //
  // status_ was only ever assigned on particular paths: the reasons engagement
  // was refused, the stages of the deorbit burn, the terminal handover, and
  // disengage(). There IS an "ENGAGED" below, but it sits inside the
  // isDeorbitPhase branch, on the cycle the burn hands over to the entry
  // guidance. A flight that comes down from orbit therefore gets it, and a
  // flight that engages directly into entry - every entry-only scenario,
  // including the forty kilometre one used for every test today - never reaches
  // it. The string then keeps whatever disengage() left in it at construction,
  // so the MFD read STATUS DISENGAGED with the vehicle flying a drag profile,
  // and the same words went into the log at the moment of engagement:
  // "engage accepted, status DISENGAGED".
  //
  // Stated first and overwritten afterwards by whichever branch has something
  // more specific to say. That ordering is the point: the default cannot go
  // stale, because it is rewritten every cycle, and it cannot mask a real
  // message, because every real message is written after it.
  status_ = "ENGAGED";

  if (phase_ == Phase::Complete || phase_ == Phase::Aborted) return command;

  // The burn runs ahead of everything. When it finishes it hands the vehicle to
  // the entry guidance on the trajectory it just created, which is the same
  // handover the entry-only scenario starts from.
  if (isDeorbitPhase(phase_)) {
    if (updateDeorbit(state, dt, command)) return command;

    guidance_->reset(state, nav_);
    phase_ = guidance_->phase();
    status_ = "ENGAGED";

  }

  if (isEntryPhase(phase_)) {
    updateRoute(state, dt);

    // THE BURN-END PLAN, IF ITS OWN FRAME WAS NOT QUIET. Preentry is where the
    // vehicle coasts and nothing is disturbed by planning, so the deferred
    // build is served here on the first quiet frame rather than lost.
    if (burnPlanPending_ && timeAcceleration_ <= kQuietWarp && dt <= kQuietStep) {
      burnPlanPending_ = false;
      planRebuildPending_ = false;
      quietFramesHeld_ = 2;
      approachReport_.emplace_back("the burn is over; planning from the trajectory it made");
      buildPlan(state);
    }

    // The plan is made again the moment the entry actually begins, and once.
    //
    // "When the burn ends" is not that moment. On the Habana deorbit the burn
    // finishes at t = 302 s and the vehicle then coasts 1960 s down a transfer
    // ellipse - fourteen thousand kilometres of ground track - before it feels
    // any air. A plan made at the end of the burn therefore anchors the line
    // the lateral channel holds fourteen thousand kilometres behind where the
    // entry starts, and the crosstrack to that line has no useful sign.
    //
    // MEASURED with the anchor there: the bank sign never reversed once. It sat
    // at +30 degrees for the whole of equilibrium glide and transition, the
    // crossrange ran from +152 km to +4910 km, and the vehicle reached 2 km of
    // altitude 5000 km from the runway. The corridor law was holding a line
    // faithfully; the line was in the wrong place.
    //
    // Preentry is where the vehicle is on its entry trajectory and has not yet
    // begun steering - no air, nothing to hold, so nothing is disturbed by
    // planning here. It is the one moment that is both after the trajectory is
    // fixed and before any of it has been flown.
    if (!planAnchoredAtEntry_ && phase_ != Phase::Preentry) {
      // ONLY ON A QUIET FRAME, and the flight this cost is worth writing down.
      //
      // buildPlan integrates the whole descent from the interface to wheel stop
      // and prints it. That is about a quarter of a second of wall clock, and a
      // quarter of a second at a time acceleration of one hundred is TWENTY-TWO
      // SECONDS of simulated time in a single step - which is what the recorder
      // measured on the Habana deorbit of 2026-08-31:
      //
      //     t=2547.41  PREENTRY   aoa 39.99  simdt  0.019 s
      //     t=2547.57  TEMP CTRL  aoa 39.99  simdt 22.548 s   bank_err 68.9 deg
      //     t=2570.12  TEMP CTRL  aoa -33.83               ang_rate 1.63
      //     t=2571.24  TEMP CTRL  aoa -33.77               ang_rate  nan
      //
      // Orbiter's own rotational integration does not survive a step that size.
      // GetAngularVel came back non-finite, every loop in this module inherited
      // it, the effectors refused the command and went to zero, and the vehicle
      // - by then at MINUS thirty-three degrees of angle of attack, so with its
      // lift pointing down - fell from 91 km to the ground still at Mach 12,
      // 6355 km short of Habana. The project owner's note on the aerodynamics
      // is right and worth keeping: losing the entry attitude more often throws
      // a vehicle UP, and this one went down because the attitude it fell into
      // had negative lift. Either way it would have burned, which this
      // simulation does not model.
      //
      // This is the second time expensive work inside one frame has cost a
      // flight; the first was a 303 second step from the aim search at a warp
      // of five hundred. The lesson did not generalise then, so it is stated
      // generally now: the module asks for a quiet frame and waits for it.
      // needsQuietFrame() is what the adapter's warp schedule reads.
      //
      // Gated on the ACCELERATION, not on the step. The first version of this
      // gate tested dt and was useless twice over: the step that has already
      // happened says nothing about the one this work will make long, and in a
      // headless run frames arrive at thousands a second so the step is short
      // at every acceleration. Measured with the dt gate in place, the module
      // read 0.026 s, decided the frame was quiet, rebuilt the plan at an
      // acceleration of two hundred, and the NEXT step was 42.9 seconds - worse
      // than the 22.5 it was meant to prevent.
      planRebuildPending_ = true;
      // BOTH: the acceleration is one AND the step just taken was small.
      //
      // The acceleration alone is not enough, and the recording says why.
      // Orbiter charges a frame at the acceleration it had when the frame
      // STARTED, so lowering it in the middle of a frame does not protect that
      // frame - the module simply does not see the step it caused. Measured on
      // Habana, 2026-08-31, with the acceleration gate already in place:
      //
      //   t=2547.620  simdt 0.198  wall 18.682  aoa  40.0
      //   t=2547.820  simdt 0.003  wall 18.802  aoa  40.0   <- the work
      //   t=2571.890  simdt 0.129  wall 18.804  aoa -33.8
      //
      // 120 ms of wall clock in the working frame, and the simulated time then
      // advanced 24.07 s - which is 0.120 s times the two hundred the frame had
      // begun at, to three figures. The module's own simdt for that frame read
      // 0.129 s and never showed it.
      //
      // Requiring the last step to be small as well proves the acceleration was
      // already in force for a whole frame before the work begins. It costs one
      // extra frame of waiting.
      if (timeAcceleration_ <= kQuietWarp && dt <= kQuietStep) {
        planAnchoredAtEntry_ = true;
        planRebuildPending_ = false;
        // Held for two more frames so the acceleration is given back on a frame
        // that did nothing, not on this one.
        quietFramesHeld_ = 2;
        approachReport_.emplace_back("the entry has begun; planning from the interface");
        buildPlan(state);
      }
    }

    if (guidance_->handover(state, nav_)) {
      // Nothing in the terminal phase serves a plan rebuild, so a request still
      // standing at the handover would never be cleared.
      planRebuildPending_ = false;
      burnPlanPending_ = false;
      // The handover fired below the interface speed with the vehicle outside
      // the zone. That is the entry failing to deliver, and it is recorded here
      // rather than left to be inferred from the wreckage: the terminal phase
      // is about to be handed a state nobody promised it could fly.
      if (zone_.ready() && !zoneMember_) {
        char line[192];
        std::snprintf(line, sizeof(line),
                      "handover failsafe: %.0f m/s, %.0f m, window %s",
                      state.groundSpeed, state.altitude - target_.elevation,
                      zoneWindow_.open() ? "missed" : "shut");
        approachReport_.emplace_back(line);
        if (zoneWindow_.open()) {
          std::snprintf(line, sizeof(line), "  the zone here was %.0f to %.0f m",
                        zoneWindow_.heightLow, zoneWindow_.heightHigh);
          approachReport_.emplace_back(line);
        }
      }

      // Choose before resetting, not after. reset() takes the target and falls
      // back to the sign of the lateral offset for the circle side, so a
      // selection made one cycle later would be correcting a guess the terminal
      // has already initialised itself from.
      selectApproach(state);
      nav_ = nav::solve(state, target_, planet_);
      terminal_->reset(state, nav_, target_);
      phase_ = terminal_->phase();
      status_ = "TERMINAL";
    } else {
      // What the terminal will cost, from the altitude the entry's own
      // reference says it will be at when it gets to the interface. Refreshed
      // every cycle because the reference is rescaled every cycle, and a
      // terminal range worked out once at engagement describes a trajectory the
      // vehicle stopped flying seconds later.
      // The ruler and the approach were made to move together here, and the
      // grid refused it. Third attempt at this class of change, third refusal,
      // and this one is not yet explained.
      //
      //   constant half circle, 21046 m        mean  20.3  worst   84.5
      //   nothing subtracted                   mean 114.6  worst  128.4
      //   the real detour of the chosen cone   mean 166.9  worst 2090.4
      //
      // The last is outside the range of the other two, which the arithmetic
      // does not allow on its own: the real detour is about 3300 m for a
      // straight-in approach at every distance from 80 km to 8200, so it should
      // sit between subtracting nothing and subtracting 21 km. It does not.
      //
      // What it does do is deliver the vehicle to the interface far better -
      // the range miss falls from 159.0 km to 43.4 and the crossrange from
      // -174.7 to -22.5 - and then land it 18613 m along and 9926 m off the
      // centreline. So the terminal phase cannot fly what it is now handed,
      // which is a different fault from the one being fixed and has to be found
      // before this is tried a fourth time.
      //
      // The suspicion, unverified: the grid cases carry 400 km of crossrange, so
      // their approaches are not straight-in and their detours are not the
      // 3300 m measured on axis. That is one command to check and it has not
      // been run.
      //
      // On the Habana flight the mechanism is not in doubt: 21046 m taken off
      // where 3342 m was due put the handover at 76.3 km where 94.0 was
      // available, and 76.3 km needed a lift-to-drag of 1.35 against a floor of
      // 1.33. See consumedRangeFrom.
      const double interfaceAltitude = guidance_->terminalInterfaceAltitude(state);
      if (interfaceAltitude > 0.0) {
        terminalInterfaceAltitude_ = interfaceAltitude;
        guidance_->setTerminalRange(terminal_->consumedRangeFrom(interfaceAltitude));
      }
      command = guidance_->update(state, nav_, target_, dt);
      aerodynamicAttitude(state, command.aoa, command.bank, command);
      phase_ = guidance_->phase();
      return command;
    }
  }

  // Chosen once, and this block no longer changes it.
  //
  // It used to say the approach is re-scored every cycle until the turn starts,
  // on the argument that the energy behind the choice keeps falling. That
  // argument was overruled inside selectApproach itself, which now returns
  // immediately once approachLocked_ is set - and its own comment gives the
  // reason: every approach costs energy to abandon, so a later re-evaluation
  // compares a path already half flown against one that has not been paid for.
  //
  // So the call here is a no-op after the first selection and only the nav solve
  // still does anything, which it would do anyway. Kept rather than deleted
  // because approachCommitted() is the hook a deliberate re-selection would use
  // if the lock is ever revisited, and because a reader who finds selectApproach
  // called here should find out here that it will decline.
  if (!terminal_->approachCommitted()) {
    selectApproach(state);
    nav_ = nav::solve(state, target_, planet_);
  }

  // The route is still being flown, so it is still being solved: the join slides
  // until the vehicle commits to the final turn, and the tracker has to know
  // where on the path the vehicle is. Stopping this at the phase boundary is
  // what would make the boundary a handover again.
  updateRoute(state, dt);

  terminal_->setRouteDistance(
      route_.valid && routeTracking_.valid ? routeTracking_.remaining : -1.0);
  command = terminal_->update(state, nav_, target_, dt);

  // THE ROUTE KEEPS THE BANK ALL THE WAY DOWN.
  //
  // Agreed with the owner on 2026-08-31 and put right on 2026-09-01: there is
  // no handover of the lateral channel. The route is flown continuously from
  // the terminal interface - taem_mach, now Mach 1 - to the ground by one law, and the terminal phase keeps only what the
  // plan said it keeps - the vertical machinery from glide slope capture down,
  // the flare and the rollout.
  //
  // Keeping the old lateral legs as a safety net was my argument and it was
  // wrong, in the owner's words: it does not know how to land, which is why the
  // new one was written. The machinery being bypassed here is the machinery
  // that commanded a turn onto a circle it could not hold, crossed the approach
  // axis twice and met the ground seventeen kilometres short.
  //
  // On the ground the route has nothing to say - the rollout is steered by
  // wheels and brakes, not by bank - so the terminal keeps it there.
  // AND NOT PAST THE START OF THE FLARE. The touchdown stage - flare, rollout,
  // braking to a stop - is the machinery this project spent weeks proving, and
  // it kept working; the route override was simply louder. On the Edwards
  // flight of 2026-09-02 the vehicle crossed the threshold at 13 m with zero
  // cross-track and the tracker, one step past the end of its last leg, fell
  // into a fallback that commanded a saturated 40 degrees of bank at 12 m. The
  // owner's instruction: give the stage that worked its authority back. The
  // route's lateral channel ends where the flare begins.
  if (route_.valid && routeTracking_.valid && !state.onGround &&
      terminal_ && !terminal_->inTouchdownStage()) {
    command.bank = routeTracking_.commandedBank;
  }

  aerodynamicAttitude(state, command.aoa, command.bank, command);
  phase_ = terminal_->phase();
  if (terminal_->finished(state)) {
    phase_ = Phase::Complete;
    status_ = "WHEEL STOP";
    command.valid = false;
  }
  return command;
}

}  // namespace deorb

#include "deorb/core/Autopilot.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

#include <cstdio>
#include <utility>
#include <vector>

namespace deorb {

namespace {

// How long before ignition the burn solution is placed, so there is time to
// turn the vehicle retrograde and settle it there.
constexpr double kIgnitionLead = 300.0;  // [s]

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
  runway_ = runway;
  preferredEnd_ = preferredEnd;
  haveRunway_ = runway.valid;
  // Nominating a runway is the pilot asking for the question to be answered
  // again, which is the one thing that reopens it.
  approachLocked_ = false;
  approach_ = terminal::ApproachOption{};
  resetReachability();
}

void Autopilot::resetReachability() {
  for (int i = 0; i < 4; ++i) approachReachable_[i] = true;
  approachLive_ = false;
}

bool Autopilot::selectApproach(const VehicleState &state, bool force) {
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
  // The commitment holds until the approach it was made to stops being flyable.
  //
  // Choosing early is what lets the entry aim at something, and it is the point
  // of all of this. But choosing early also means choosing on less information,
  // and a commitment that cannot be undone even by its own subject becoming
  // unreachable would be worse than what it replaces: the old code at least
  // chose at the handover, with everything known.
  //
  // So the lock yields to exactly one thing, and it is not a cost comparison -
  // it is the chosen approach failing the same reachability test it was chosen
  // under. That cannot oscillate. The ratchet lets each of the four fail once
  // and never readmits it, so a whole flight can reopen the question at most
  // four times, and every reopening is a fact about the vehicle rather than a
  // change of preference about the approach.
  // Only while the entry is still flying, which is what force == false means
  // here. Past the handover the footprint is not a statement about anything:
  // it measures what the ENTRY guidance can still fly, and the entry guidance
  // has stopped. Left ungated it declared the committed approach unreachable on
  // every terminal cycle, reopened the choice, and handed the alignment phase a
  // fresh side to fly to ten times a second - the exact failure the commitment
  // exists to prevent. Grid mean 23.3 to 244.2, measured 2026-08-28.
  if (!force && approachLocked_ &&
      !approachReachable_[terminal::ApproachSelector::optionIndex(approach_.runwayEnd,
                                                                  approach_.hacSide)]) {
    approachLocked_ = false;
  }
  if (approachLocked_) return false;
  if (!haveRunway_ || !terminal_) return false;

  const terminal::HacGeometry hac = terminal_->hacGeometry();
  if (!hac.valid()) return false;

  selector_.configure(profile_, planet_, hac);

  approachOptions_.clear();
  // The reach mask is NOT passed in yet, deliberately.
  //
  // It is computed below, recorded, and reported, because it is the evidence
  // the next change is built on. It is not allowed to change the choice,
  // because the comparison it is made of - an approach's ground track around
  // the cone against a footprint measured along a great circle to the threshold
  // - compares two different lengths, and letting a mismatched test veto an
  // approach cost the grid its worst case twice over today. An instrument that
  // is known to be miscalibrated may be read; it may not be steered by.
  terminal::ApproachOption best =
      selector_.select(runway_, state, wind_, &approachOptions_, preferredEnd_);
  if (!best.target.valid) return false;

  // Which of them the entry can still deliver.
  //
  // The footprint is the range this vehicle can fly from here down to the
  // terminal interface between the steepest and the shallowest profile it is
  // allowed to hold - the reachable set, and the honest one, because it is
  // computed from the drag profile at this mass and this attitude rather than
  // from a nominal. An approach asks for its whole ground track to the runway,
  // so what it asks OF THE ENTRY is that track less what the terminal phase
  // will consume, which is the same allowance the entry is already flying to.
  //
  // Comparing those two is the whole test, and there is no constant in it.
  // Likewise the ratchet itself: it is a statement about the entry's reach and
  // is only meaningful while there is an entry left to reach with.
  if (!force && guidance_ && entryTerminalRange_ > 0.0) {
    const guidance::Footprint reach = guidance_->footprint(state);
    reachMin_ = reach.minRange;
    reachMax_ = reach.maxRange;
    if (reach.maxRange > reach.minRange) {
      bool narrowed = false;
      for (const terminal::ApproachOption &o : approachOptions_) {
        const double asked = o.requiredRange - entryTerminalRange_;
        const int i = terminal::ApproachSelector::optionIndex(o.runwayEnd, o.hacSide);
        approachAsked_[i] = asked;
        if (asked >= reach.minRange && asked <= reach.maxRange) continue;
        if (!approachReachable_[i]) continue;
        approachReachable_[i] = false;
        narrowed = true;
      }
      // The first one to fall out is the moment the question acquired an
      // answer. Before it, all four were reachable and the choice was below the
      // resolution of the lever that would have to serve it.
      if (narrowed) approachLive_ = true;
      {

      }
    }
  }

  // Every cycle of an entry passes through here and most of them decline. That
  // is the point: while all four approaches are reachable, being wrong costs
  // one rescaling of a profile that is rescaled every cycle anyway, so nothing
  // is chosen, nothing is steered differently, and there is nothing to chatter.
  //
  // This is what makes the chattering objection recorded above survivable. That
  // measurement is real and is not being waved away - re-scoring freely threw
  // the crossrange from +16 km to -19 km and back - but it describes the
  // vehicle near the field, where changing the answer means a reversal at the
  // bank limit. Out here the answer is not connected to anything yet.
  if (!approachLive_ && !force) {
    writeApproachReport();
    return false;
  }

  approach_ = best;
  target_ = approach_.target;

  // The SIDE is not applied here, and that is the whole of the split.
  //
  // These are two decisions with three orders of magnitude between them, and
  // averaging them into one four-way argmin was costing the larger one. Over
  // the entry window of the Habana deorbit of 2026-08-28, measured by the same
  // tangent form the terminal phase flies:
  //
  //   the two runway ENDS      52.7 to 53.7 km apart, and the cheaper one never
  //                            changed - zero sign changes over the whole entry
  //   the two cone SIDES       0.0 to 62.2 m apart, median 10.2 m
  //
  // Fifty three kilometres against ten metres. The end is a real decision about
  // range, it is stable enough to make once and keep, and the entry must know
  // it because its own handover range cannot be computed without it. The side
  // is below the resolution of anything the entry does - it could not steer to
  // ten metres at nine thousand kilometres if it wanted to - and it is the one
  // whose change costs a reversal at the bank limit. So it waits for the
  // terminal phase, where it is cheap to make and expensive to have got wrong.
  // Nothing is applied unless this is the forced call, because until the two
  // phases measure the same interface an applied choice aims the entry at a
  // path it is not measuring. selectApproach still runs every cycle of the
  // entry: it scores the four, keeps the reachability ratchet, and writes the
  // report, so a recording shows what the choice WOULD have been and when it
  // stopped being free - which is the evidence the next change needs.
  if (!force) {
    writeApproachReport();
    return false;
  }
  terminal_->setApproachSide(approach_.hacSide);
  approachLocked_ = true;

  // Every candidate, with what it costs and why. The choice is made once and
  // then flown for the rest of the descent, so if it is the wrong one there is
  // no later evidence of what the alternatives were. Reasoning about them from
  // outside failed repeatedly during 2026-08-25: three separate accounts of why
  // a particular end had been chosen were all wrong, because each rebuilt the
  // runway frame by hand and got it slightly different.
  writeApproachReport();
  return true;
}

void Autopilot::writeApproachReport() {
  approachReport_.clear();
  for (const terminal::ApproachOption &o : approachOptions_) {
    char line[256];
    std::snprintf(line, sizeof(line),
                  "end %d side %+d: range %.0f km, turn %.0f deg, need %.0f m, have %+.0f m, "
                  "corridor %.0f m, cost %.3f%s%s",
                  o.runwayEnd, o.hacSide, o.requiredRange / 1000.0,
                  o.turnAngle * 180.0 / 3.14159265358979323846, o.requiredEnergy,
                  o.energyMargin, o.corridorHalfWidth, o.cost,
                  o.feasible ? "" : " REJECTED: ", o.feasible ? "" : o.rejection);
    approachReport_.emplace_back(std::string(line) + (o.reachable ? "" : " OUT OF REACH"));
  }
  if (!approachLive_) {
    approachReport_.emplace_back(
        "all four reachable: the choice cannot matter yet and is not being made");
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
  resetReachability();
  entryTerminalRange_ = 0.0;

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

  nav_ = nav::solve(state, target_, planet_);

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
  const bool pastInterface = state.groundSpeed <= profile_.guidance.taemVelocity ||
                             (terminalRange > 0.0 && nav_.rangeToGo <= terminalRange);
  if (pastInterface && terminal_) {
    // Engaged with the interface already behind: there is no entry to spread
    // the choice over, so it is made here whether or not it has become live.
    selectApproach(state, true);
    terminal_->reset(state, nav_, target_);
    phase_ = terminal_->phase();
    status_ = "TERMINAL";
  }

  engaged_ = true;
  return true;
}

void Autopilot::setDeorbitBudget(double deltaV, double burnAcceleration) {
  deorbitBudget_ = std::max(deltaV, 0.0);
  burnAcceleration_ = std::max(burnAcceleration, 0.0);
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
}

Command Autopilot::update(const VehicleState &state, double dt) {
  nav_ = nav::solve(state, target_, planet_);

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
    if (guidance_->handover(state, nav_)) {
      // Choose before resetting, not after. reset() takes the target and falls
      // back to the sign of the lateral offset for the circle side, so a
      // selection made one cycle later would be correcting a guess the terminal
      // has already initialised itself from.
      //
      // Forced, because this is the last moment there is. Normally the choice
      // has already been made a few hundred kilometres back, when the first
      // approach left the footprint; this catches the flight where all four
      // stayed reachable to the end, and on that flight choosing here costs
      // nothing, which is exactly what all four being reachable means.
      selectApproach(state, true);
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
      const double interfaceAltitude = guidance_->terminalInterfaceAltitude(state);
      if (interfaceAltitude > 0.0) {
        terminalInterfaceAltitude_ = interfaceAltitude;
        entryTerminalRange_ = terminal_->consumedRangeFrom(interfaceAltitude);
        guidance_->setTerminalRange(entryTerminalRange_);
      }

      // The entry does NOT choose its approach yet, and the reason is measured.
      //
      // Everything needed to choose is here and has been all along, and choosing
      // early is plainly the right architecture: the entry should aim at the
      // approach it will fly rather than at a point belonging to none of them.
      // It was built, and it made every case on the dispersion grid worse.
      //
      //   choose at the handover, as before      mean  23.3  worst  135.4
      //   choose when the first candidate
      //     leaves the footprint, 154 km out     mean 582.8  worst 2349.2
      //   choose from the first cycle the
      //     guidance has range authority         mean 1028.3 worst 2458.8
      //   choose early, with the terminal
      //     allowance following the chosen turn  mean 243.1  worst 2066.5
      //
      // All 36 cases, shipped gains, 2026-08-28. The worst case misses by 36 km
      // however early or late the choice is made, and 36 km is the separation
      // between the two runway ends.
      //
      // The cause is not the timing and it is not the spiral allowance, which
      // is why moving one and fixing the other only recovered half of it. It is
      // that the entry measures its range as a GREAT CIRCLE to the threshold,
      // while the approach it would be aiming at is a ground track AROUND the
      // alignment cone - and those differ by up to 51 km at one instant on one
      // flight. Telling the entry which approach to fly, while it goes on
      // measuring the distance to a different path, aims it accurately at
      // somewhere it is not going.
      //
      // So the choice waits for the two phases to agree on what the interface
      // between them IS, which is a separate change and the one this turned out
      // to need first. Every piece of the machinery is in place and measured:
      // the reachability ratchet, the four-way scoring with a reach mask, the
      // turn routed into the terminal allowance, and the recording columns that
      // showed all of the above.
      selectApproach(state, false);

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
    selectApproach(state, true);
    nav_ = nav::solve(state, target_, planet_);
  }

  command = terminal_->update(state, nav_, target_, dt);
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

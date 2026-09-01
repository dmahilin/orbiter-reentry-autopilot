#include "deorb/core/guidance/DragProfileGuidance.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace deorb {
namespace guidance {


namespace {

// Dynamic pressure below which the angle of attack ceiling does not act. Under
// it there is no aerodynamic moment to hold and saturated pitch effectors mean
// a slew, not a loss of attitude.

// Fraction of the measured attitude-holding limit below which the ceiling does
// not act at all. Half of it: the vehicle demonstrably holds the entry attitude
// up to the measured point, so a protection that fires well below it is
// protecting against nothing and costing the entry its attitude.
// Fraction of the measured attitude-holding pressure at which the bank limit
// starts closing. The same three quarters the reference profile already keeps
// to, so the two protections agree instead of arguing.
constexpr double kBankReliefStart = 0.75;

// Bounds on how far ahead the relief looks. The lead itself is computed from
// the state; these only keep it sane when the sink or the lift is near zero.
constexpr double kBankReliefMinLead = 5.0;   // [s]
constexpr double kBankReliefMaxLead = 60.0;  // [s]


// How fast the commanded attitude gives way when the controls are saturated,
// and how fast it comes back when they are not.
//
// Giving up has to be quicker than recovering, or the loop hunts: it would give
// back exactly what it took and saturate again. Two degrees a second down and
// half a degree a second up is a four to one ratio, which is enough separation
// to settle. Both are design choices and both are candidates for the harness to
// score; what is not a choice is that the vehicle cannot be asked to hold an
// attitude it has no authority left for.

// Recover only when there is real margin, not the moment saturation ends.

}  // namespace

namespace {

// Below this there is not enough measured drag for the ratio in the bank
// solution to mean anything.
constexpr double kMinDrag = 1e-3;  // [m/s^2]

// Below this the arrest distance in the lateral lead is meaningless: dividing
// the outward rate by a lateral acceleration that is not there returns thousands
// of kilometres, which the clamp to the corridor would then swallow in silence.
// Named so the degenerate case is visible.
constexpr double kNoOutwardRate = 1e-6;  // [m/s]
constexpr double kMinLateralAccel = 0.01;  // [m/s^2]

// Largest azimuth offset the range recovery may ask the lateral loop to hold.
//
// A geometric break-even, not a tuned value, and it contains no vehicle
// property at all, so it transfers unchanged to any vehicle. Holding an azimuth
// error psi closes great-circle range at V cos psi while building lateral
// offset at V sin psi. At 45 degrees those are equal: past it every further
// second spends more track going sideways than it buys in range extension, and
// the offset has to be flown back out of a budget that is shrinking.
//
// The extension it buys is 1 / cos 45 deg = 1.41 on top of max_profile_scale.
// Full airbrake travel in this many seconds. CANDIDATE: the vessel animates its
// airbrake over about a second and nothing has been measured about how fast the
// drag loop tolerates the change, so this is deliberately slower than the
// hardware and is a placeholder until the harness has scored it.
constexpr double kSpeedbrakeRate = 1.0 / 4.0;

constexpr double kSTurnAzimuthLimit = 0.7853981633974483;  // 45 deg [rad]

}  // namespace

bool DragProfileGuidance::configure(const VehicleProfile &profile, const PlanetModel &planet,
                                    std::string &error) {
  std::vector<std::string> missing;
  if (!profile.validate(missing)) {
    error = "profile incomplete: " + missing.front();
    return false;
  }
  if (planet.scaleHeight <= 0.0) {
    // The reference altitude rate is derived from the exponential atmosphere.
    // Without a scale height the controller has no vertical reference at all,
    // and would fly on the drag error alone.
    error = "planet has no atmosphere scale height";
    return false;
  }

  vehicle_ = profile;
  planet_ = planet;
  params_ = profile.guidance;
  reference_.configure(params_, planet, profile);
  error.clear();
  return true;
}

void DragProfileGuidance::reset(const VehicleState &state,
                                const nav::NavSolution &navSolution) {
  phase_ = Phase::Preentry;
  started_ = false;
  dragIntegral_ = 0.0;
  commandedBank_ = 0.0;
  reference_.setScale(1.0);

  // Start banked towards the target rather than away from it. Getting this
  // backwards costs a reversal at the worst possible moment, right at entry
  // where the deadband is widest.
  bankSign_ = navSolution.azimuthError > 0.0 ? -1 : 1;

  diagnostics_ = Diagnostics{};
  diagnostics_.regulatedQuantity = "DRAG";
  (void)state;
}

double DragProfileGuidance::commandedAoa(const VehicleState &state) const {
  // One definition of the schedule, shared with the reference profile. The
  // profile has to predict with the same schedule the strategy commands, and
  // two copies of it would only stay equal until one of them was edited.
  const double sound = planet_.speedOfSoundSL > 0.0 ? planet_.speedOfSoundSL : 1.0;
  const double scheduled = scheduledAoa(vehicle_, params_.taemMach, state.mach);

  // Just the schedule. The energy modulation is solved in update(), where the
  // profile can be probed at a trial attitude; doing it here from the previous
  // cycle's answer is the delayed feedback that oscillated.
  return scheduled;
}

void DragProfileGuidance::updateBankSign(const VehicleState &state,
                                         const nav::NavSolution &navSolution,
                                         double deadbandFloor) {
  // The deadband schedules on ground speed: it is about how much ground
  // track is left to correct in, not about aerodynamics.
  //
  // The range loop raises the floor under it when it needs the ground track
  // lengthened, and that is the whole entry S-turn. Widening the band makes the
  // lateral loop hold a heading away from the target instead of nulling it, so
  // the vehicle flies further to cover the same range. Nothing here commands a
  // bank: the magnitude is still the range loop's alone.
  // The corridor around the plan's line when there is one, the deadband when
  // there is not.
  //
  // The vehicle weaves down a line of stated width: outside the left edge it
  // banks right, outside the right edge it banks left, and between them the
  // sign holds. Every reversal is therefore triggered by a POSITION, which is
  // what makes each one correct the last. A law keyed on speed cannot do that -
  // it flips where it was told to flip whether or not the previous flip worked,
  // and the solved schedule that did exactly this chose a 1515 km excursion and
  // wrecked both long entries.
  //
  // The line and the corridor come from the plan and there are no gains here.
  // What decides the weave is the width alone: the vehicle leaves an edge, the
  // reversal turns it round, it crosses to the other edge, and the half period
  // is roughly 2*sqrt(2*A*R) for a lateral turn radius R. That is a geometric
  // statement about the corridor, not a tuning, and it is why the width is the
  // one number to measure.
  //
  // A corridor of zero means no plan, and then the deadband stays. A strategy
  // asked to fly without a plan should fly the way it always did.
  if (aimCorridor_ > 0.0) {
    const double radius = planet_.meanRadius > 0.0 ? planet_.meanRadius : state.radius;
    const double across = nav::crossTrackToLine(state.lat, state.lon, aimLineLat_, aimLineLon_,
                                                aimLineBearing_, radius);
    diagnostics_.aimCrossTrack = across;
    diagnostics_.aimCorridor = aimCorridor_;

    // Reverse on where the vehicle WILL BE, not on where it is.
    //
    // Switching at the edge is switching too late, and by a factor rather than
    // by a little. When the command comes the vehicle is still pointing
    // outward: the bank has to roll through zero to the other side, and only
    // then does the heading start closing. Every second of that is flown
    // further out.
    //
    // MEASURED on the Habana deorbit of 2026-08-31, corridor +-50 km: the four
    // reversals were commanded exactly on the edge and the vehicle then ran to
    // 115.6, 220.0, 204.0 and 192.9 km - overshoots of 65.6, 170.0, 154.0 and
    // 142.9 km, the largest 4.4 times the edge it was supposed to hold. The
    // width was not controlling anything; the roll inertia was.
    //
    // So the law reverses when the PREDICTED excursion reaches the edge. The
    // prediction has no new constant in it. Lateral acceleration in a banked
    // glide is the horizontal component of the lift the vehicle already has,
    // D*(L/D)*sin(bank); the roll takes 2*bank/rate to cross to the mirror
    // bank; the vehicle drifts v*sin(psi) throughout, and once the new bank is
    // in, closing the heading error psi costs a further v^2 sin^2(psi) over
    // twice that acceleration. Every term is a state or a profile figure.
    // How fast the crosstrack itself is growing.
    //
    // crossTrackToLine counts a point positive to the LEFT of the line's
    // course, so its rate is the component of velocity along that same left
    // normal - which points at the course minus ninety degrees. That component
    // is -v sin(heading - course), and the minus sign is the whole of it: with
    // it the wrong way round the law reads a vehicle leaving the corridor as
    // one returning to it and never leads at all.
    const double outward = -state.groundSpeed * std::sin(
        nav::wrapPi(state.heading - aimLineBearing_));

    // The excursion the vehicle will add AFTER the command to reverse: the
    // drift while the bank rolls across, plus the distance it takes to stop the
    // outward rate once the new bank is in. It is computed whichever way the
    // vehicle is going, because it is now two things at once - the lead the
    // position law reverses on, and the test of whether the position law can be
    // used at all.
    const double bank = std::fabs(commandedBank_);
    double excursion = std::numeric_limits<double>::infinity();
    {
      const double rollRate = vehicle_.maxBankRate > 0.0 ? vehicle_.maxBankRate : 0.1;
      const double rollTime = 2.0 * bank / rollRate;

      // The attitude the vehicle IS flying, not the one it was asked for: the
      // lift available to turn with is the lift it has now.
      const double lateralAccel = state.dragAccel *
                                  vehicle_.aero.liftToDrag(state.mach, state.aoa) *
                                  std::sin(bank);
      const double drift = std::fabs(outward) * rollTime;
      if (lateralAccel > kMinLateralAccel) {
        excursion = drift + outward * outward / (2.0 * lateralAccel);
      } else if (std::fabs(outward) < kNoOutwardRate) {
        // No acceleration to turn with AND nothing to turn: the vehicle is
        // running along the line, so there is no excursion to predict and the
        // missing acceleration decides nothing. Written out because the
        // quotient below is 0/0 here, and reading that as "cannot be brought
        // back at any distance" would hand a vehicle that is exactly on course
        // to the wrong law.
        excursion = drift;
      }
    }

    // Published finite. An excursion of infinity is honest - it means the
    // vehicle has no lateral acceleration at all and cannot be brought back by
    // any distance - but a recording with "inf" in a column is a recording that
    // will not parse, and the point of this column is to be read.
    diagnostics_.aimExcursion = std::min(excursion, 1.0e9);
    diagnostics_.aimLead = 0.0;

    // THE CROSSOVER, and it is the whole of the owner's decision of 2026-08-31.
    //
    // A corridor law reverses on POSITION, and that only means something where
    // the vehicle can stop itself inside the corridor. At entry speed it
    // cannot, and the first recording that ever contained the lateral state
    // said so without ambiguity: over one entry the vehicle was inside its own
    // +-50 km corridor for 5.6 per cent of the samples, its median offset from
    // the line was 239 km and its worst 369, a reversal was "pending" for 97.1
    // per cent of the flight, and three reversals were taken in the whole
    // descent. The width decided nothing. What set the amplitude was how fast
    // the vehicle can turn, and the stated band was a line it crossed on the
    // way past.
    //
    // Worse than useless, it was harmful: where the weave happens to be when
    // the energy runs out is then the lateral miss, and the same scenario flown
    // twice gave +31 m and +46 km.
    //
    // So the position law flies only when the predicted excursion FITS in the
    // corridor. Above that the azimuth law flies - a deadband on the heading
    // error, scheduled on speed, which is a quantity this vehicle can actually
    // hold. The crossover introduces no constant: it is the excursion against
    // the corridor, both already computed, and it falls where the position law
    // stops being able to do its job.
    //
    // The clamp that used to stand here, lead = min(lead, corridor), was this
    // same comparison used to hide the answer instead of act on it. When it
    // bound, the edge went to zero and the law asked for a reversal at the
    // centre line - and it bound for most of every entry.
    // And it does not fly at all while the range loop is asking for an S-turn.
    //
    // The corridor is the SHORTEST path to the aim line. An S-turn floor is the
    // range loop saying the ground track has to be LONGER, and it says it by
    // widening the azimuth deadband so the vehicle holds a heading away from
    // the target. The position law never reads that floor - it takes its
    // decision from a distance and returns - so where the two overlap the
    // demand to lengthen is thrown away and the vehicle flies the short line it
    // was trying not to fly.
    //
    // Measured on the Habana deorbit of 2026-08-31, which is the one case in
    // the shipped set that arrives LONG rather than short. The profile scale
    // sat on its ceiling of 1.80 for the whole of the equilibrium glide with a
    // range error of +524 km median, so maximum drag was already spent and the
    // S-turn was the only lever left. It was commanded - a floor of up to 45
    // degrees, non-zero in 65.7 per cent of the entry - and 36.3 per cent of
    // those samples were under the position law, which discarded it. The
    // vehicle overflew Habana and came down 108 km past it.
    //
    // Holding 27 degrees off course, the median floor asked for, lengthens the
    // track by a factor of 1/cos, about twelve per cent, which over that entry
    // is roughly a thousand kilometres against an excess of five hundred.
    if (!(excursion < aimCorridor_) || deadbandFloor > 0.0) {
      diagnostics_.lateralPositionLaw = false;
      diagnostics_.bankSign = bankSign_;
    } else {
      diagnostics_.lateralPositionLaw = true;

      // Coming back towards the line needs no lead at all, and adding one there
      // would reverse early and start the hunt the lead exists to end.
      const double lead = outward * across > 0.0 ? excursion : 0.0;
      const double edge = aimCorridor_ - lead;
      diagnostics_.aimLead = lead;

      // Positive is to the LEFT of the line's course, so a vehicle out there
      // has to turn right to come back, and a positive bank sign turns it
      // right.
      if (across > edge) {
        bankSign_ = 1;
      } else if (across < -edge) {
        bankSign_ = -1;
      }

      diagnostics_.bankSign = bankSign_;
      diagnostics_.lateralReversalPending = std::fabs(across) > edge;
      return;
    }
    // Falls through to the azimuth law below, with the corridor numbers left
    // published so a recording shows what the position law would have seen.
  } else {
    diagnostics_.aimCrossTrack = 0.0;
    diagnostics_.aimCorridor = 0.0;
    diagnostics_.aimLead = 0.0;
    diagnostics_.aimExcursion = 0.0;
    diagnostics_.lateralPositionLaw = false;
  }

  const double deadband = std::max(params_.azimuthDeadband(state.groundSpeed), deadbandFloor);

  // Positive bank puts the right wing down and turns the vehicle right, which
  // increases the heading and therefore increases the azimuth error. So an
  // error to one side is corrected by banking to the other.
  if (navSolution.azimuthError > deadband) {
    bankSign_ = -1;
  } else if (navSolution.azimuthError < -deadband) {
    bankSign_ = 1;
  }
  // Inside the deadband the sign is held. That is the whole point: reversing on
  // every zero crossing would spend RCS propellant and shake the vehicle for no
  // guidance benefit.

  diagnostics_.bankSign = bankSign_;
  diagnostics_.lateralReversalPending = std::fabs(navSolution.azimuthError) > deadband;
}

Command DragProfileGuidance::update(const VehicleState &state,
                                    const nav::NavSolution &navSolution, const Target &target,
                                    double dt) {
  (void)target;
  Command command;

  // The schedule says what attitude the reference wants. This says what the
  // vehicle can actually hold, and the smaller of the two is what gets
  // commanded.
  //
  // Nothing here knows the vehicle's pitching moment, and nothing needs to. The
  // adapter reports how much of the pitch authority the controls are using; if
  // that is at its limit the attitude is not being held whatever the schedule
  // says, so the demand comes down until it is. When the authority frees up
  // again the demand walks back towards the schedule.
  //
  // Measured, this is what was happening without it: at four thousand eight
  // hundred pascals the elevator and the pitch jets both went to their stops
  // and stayed there for seven hundred and fifty samples while the angle of
  // attack fell from the commanded fifty degrees to fourteen and oscillated.
  // The angle of attack is the schedule and nothing else lowers it.
  //
  // An authority based ceiling used to live here, cutting the commanded
  // attitude whenever the pitch effectors looked saturated. It was wrong twice
  // over. It measured the wrong thing - pitchAuthority is the larger of the two
  // effector fractions, so a saturated elevator read as full authority while
  // the jets still had half their moment unused - and it acted on the wrong
  // quantity, because the entry attitude is thermal protection and is not the
  // guidance's to spend. Dynamic pressure is now relieved with bank, below.
  const double scheduled = commandedAoa(state);
  command.aoa = scheduled;
  diagnostics_.aoaCeiling = 0.0;

  // Preentry is open loop. There is no useful aerodynamic force yet, so the
  // vehicle holds the entry attitude and waits.
  //
  // What counts as useful is asked of the flight condition, not read from a
  // constant. The closed loop steers by rotating the lift vector, so it can
  // steer as soon as that lift is a real fraction of what it has to work
  // against, which is gravity less the centrifugal term. A fixed drag figure
  // cannot know that: at eighty two kilometres this vehicle reached forty nine
  // hundredths of a metre per second squared against a threshold of five
  // tenths, missed it by a hundredth at the bottom of the first long period
  // oscillation, climbed back out, and flew half its remaining range with the
  // guidance still waiting and the bank still at zero, which is full lift up
  // and the very thing holding it out of the atmosphere.
  if (!started_) {
    const double g = nav::gravity(planet_, state.radius);
    const double centrifugal =
        state.radius > 0.0 ? state.groundSpeed * state.groundSpeed / state.radius : 0.0;
    const double toBalance = std::fabs(g - centrifugal);
    const double liftToDrag = reference_.liftToDragAt(state.groundSpeed);

    // A quarter is the fraction of that balance the lift has to be able to
    // supply before rotating it is worth anything. Below it the bank command
    // moves the trajectory less than the atmosphere's own variation does.
    double threshold = params_.preentryDragThreshold;
    if (liftToDrag > 0.0 && toBalance > 0.0) {
      threshold = std::min(threshold, 0.25 * toBalance / liftToDrag);
    }

    if (state.dragAccel < threshold) {
      phase_ = Phase::Preentry;

      // Wings level is not neutral. It is FULL LIFT UP, and on the way in that
      // is the one attitude that undoes the burn.
      //
      // The comment on the threshold above already said so - "the bank still at
      // zero, which is full lift up and the very thing holding it out of the
      // atmosphere" - and it happened again, measured this time. On the SLF
      // deorbit of 2026-08-31 the burn placed the osculating perigee at 87.7 km
      // and it stayed there through the whole coast: 87682, 87674, 87695,
      // 87694, 87690, 87734, 87676, 87686, 87714, 87730, 87735 m. Then over the
      // last ten kilometres of descent, with drag rising from 0.018 to
      // 0.093 m/s2 and the bank still at zero, the lift raised the perigee to
      // 88176 and then 91633 m. The vehicle bottomed at 91.7 km and left the
      // atmosphere. Four kilometres of perigee, thrown away by an attitude the
      // guidance was holding because it had decided it was not steering yet.
      //
      // So preentry holds ZERO VERTICAL LIFT instead: the same open loop, the
      // same entry attitude presented to the flow, but the lift vector on its
      // side where it can neither raise the perigee nor lower it. The sign
      // follows the lateral channel so that the roll is already where the first
      // steering command will want it.
      //
      // ONLY while the trajectory can still be thrown away, and that has a
      // sharp physical boundary: the osculating perigee.
      //
      // Above the surface the vehicle is on an orbit that comes back, and lift
      // up is what keeps it coming back. Below the surface it is going to hit
      // the ground whatever attitude it holds, nothing can be protected, and
      // wings level is the calmer place to wait.
      //
      // The two flown cases sit on opposite sides of it and were measured
      // rather than assumed. The SLF deorbit of 2026-08-31 coasted with a
      // perigee of +88045 m - an orbit that returns - and wings level pushed it
      // to 91633 m and out. The entry-interface scenario starts with a perigee
      // of -31719 m, thirty-one kilometres inside the planet, and holding zero
      // vertical lift there only made it dive early: flown with the bank on
      // regardless it landed 124.5 km short and 122.0 km off, against 625 m and
      // 1 m with wings level.
      //
      // What this does NOT do, and the project owner named it before the fix
      // was flown: zero vertical lift only stops the perigee being pushed UP.
      // If the pass removes too little energy before perigee, the apogee after
      // it is still outside the atmosphere and the vehicle leaves anyway - it
      // aerobrakes over several passes instead. Measured on that same deorbit:
      // one pass took the apogee from 400190 m to 138182 m, and the vehicle
      // went round again. That is a burn-targeting condition, not an attitude
      // one, and it needs the osculating apogee - which is why the recorder now
      // carries both.
      double perigee = 0.0, apogee = 0.0;
      nav::osculatingOrbit(state, planet_, perigee, apogee);
      command.bank = perigee > 0.0 ? bankSign_ * vehicle_.maxBankAngle : 0.0;
      command.valid = true;
      diagnostics_.reference = 0.0;
      diagnostics_.actual = state.dragAccel;
      diagnostics_.error = 0.0;

      // THE PLAN IS VISIBLE FROM HERE, not from the entry interface.
      //
      // aimCrossTrack and aimCorridor are written in updateBankSign, which is
      // downstream of this return, so for the whole coast from the burn to
      // about 90 km they stayed at zero. Everything that reads them - the
      // recorder, and the MFD, which gates its corridor readout on
      // aimCorridor > 0 - concluded there was no plan. There was: it closed at
      // burn-out and sat there untouched for 2252 seconds. Only its
      // instrumentation was missing, and the owner reasonably read that as the
      // plan not existing until 90 km.
      //
      // Nothing is commanded from these. Preentry still holds its attitude and
      // takes no notice of the offset; this only says where the vehicle is
      // against the line it will have to fly.
      if (aimCorridor_ > 0.0) {
        const double r = planet_.meanRadius > 0.0 ? planet_.meanRadius : state.radius;
        diagnostics_.aimCrossTrack = nav::crossTrackToLine(state.lat, state.lon, aimLineLat_,
                                                           aimLineLon_, aimLineBearing_, r);
        diagnostics_.aimCorridor = aimCorridor_;
      }
      return command;
    }
    started_ = true;
  }

  const double radius = state.radius;

  // Ground speed parameterises the profile, because the profile is a statement
  // about range against velocity and range is measured over the ground.
  const double speed = std::max(state.groundSpeed, 1.0);

  // Range control. The terminal phase consumes ground range of its own between
  // the terminal interface and touchdown, so the entry aims to arrive with that
  // much still to fly rather than with none.
  // THE ROUTE'S OWN LENGTH when one is flying, and a great circle when not.
  //
  // The difference is every turn on the way home. A great circle range charges
  // for none of them, so the profile scale was always solving for a path
  // shorter than the one the vehicle would fly, and the shortfall arrived as a
  // surprise at the end - which is where the entry kept meeting the ground
  // short of the runway.
  const double entryRangeToGo =
      routeValid_ ? routeRange_ : navSolution.rangeToGo - terminalRange_;

  // Attitude as an energy control, solved here rather than scheduled. The
  // bisection leaves the flight condition set at the attitude it settled on, so
  // the range solution below is computed for the attitude actually commanded.
  // That is the whole point: the prediction is of the trajectory the vehicle
  // will fly, not of one it might have flown.
  command.aoa = reference_.aoaForRange(entryRangeToGo, speed, radius, command.aoa,
                                       state.mass, state.mach, speed);

  // Bounded by what the nose can actually be brought to from where it is.
  //
  // aoaForRange answers an energy question and knows nothing about whether the
  // attitude it wants can be held, let alone reached. On the 400 km deorbit of
  // 2026-08-27 it asked for forty degrees at Mach 2.7 while fourteen was being
  // flown, in one cycle, at 3000 Pa - and the vehicle got to eighteen and
  // stopped, because the holding limit has a minimum of about 2000 Pa at twenty
  // degrees and the path from fourteen to forty goes straight through it.
  //
  // Commanding the unreachable angle is not merely useless. It hands the
  // attitude loop a standing error it can never remove, which is exactly the
  // condition an integrator is worst in, and it leaves the drag loop believing
  // it has asked for drag it will never get.
  // And then spent DOWNWARDS, if the bank has nothing left.
  //
  // The two levers pull opposite ways and cannot both be served: raising the
  // attitude shortens the track, lowering it buys bank authority and lengthens
  // the track. Authority wins, and the reason is not a preference. Without a
  // bank the lateral channel does not exist at all - measured on the Habana
  // entry, eleven hundred seconds of exactly zero bank and 396 km of offset
  // that nothing could take out - while the range loop still has the profile
  // scale, which is its own lever and untouched by this.
  //
  // Above the profile's hold Mach this does nothing whatever. The attitude
  // there is thermal protection and is not the guidance's to spend, so the bank
  // is allowed to sit on its stop and the cost is paid deliberately.
  {
    const double g = nav::gravity(planet_, radius);
    const double centrifugal = radius > 0.0 ? speed * speed / radius : 0.0;
    const double demandNow = g - centrifugal + reference_.altitudeAccel(speed, radius);
    command.aoa = reference_.aoaForBankAuthority(demandNow, speed, radius, command.aoa,
                                                 state.mass, state.mach);
  }

  const double reachable =
      reference_.reachableAoa(state.aoa, command.aoa, state.dynPressure);
  diagnostics_.aoaCeiling = reachable;
  command.aoa = reachable;
  // The reference must describe the attitude that SURVIVED the clamp. It was
  // left at the unclipped one, so the range solution, the drag reference and
  // the ceiling all described an attitude the vehicle had just been refused -
  // and between Mach 1 and 4, where the clamp binds hardest, that is the whole
  // braking regime. Found by the review of 2026-09-01.
  reference_.setFlightCondition(state.mass, command.aoa, state.mach, state.groundSpeed);
  rangeSolution_ = reference_.solveForRange(entryRangeToGo, speed, radius);
  const double scaleStep = params_.profileScaleRate * std::max(dt, 0.0);
  const double scaleDelta =
      std::clamp(rangeSolution_.scale - reference_.scale(), -scaleStep, scaleStep);
  reference_.setScale(reference_.scale() + scaleDelta);

  // What to do when the profile cannot fly the range. The two directions are
  // not mirror images and must not share a branch.
  //
  // Long. The vehicle has more energy than the range left can absorb at the
  // steepest reference it is allowed. Section 3.9 answers this with the S-turn:
  // turn away from the straight-in solution until the energy comes back to
  // something the direct path can take. The entry has no lateral controller of
  // its own to do that with and must not grow one, so the range loop states the
  // azimuth offset it needs and the existing lateral loop holds it as a floor
  // under its deadband.
  //
  // The offset is geometry with nothing tuned in it. Holding an azimuth error
  // psi closes great-circle range at V cos psi while the profile still flies its
  // full track, so the range the profile must fly is stretched by 1/cos psi.
  // Setting that equal to the surplus inverts to psi = acos(rangeToGo/minRange),
  // which is zero exactly at the footprint edge and grows continuously out of
  // it. No trigger to arm, no hysteresis to choose, no way to chatter.
  //
  // Short. The vehicle cannot reach, and an unpowered vehicle has nothing left
  // to try: it is already flying the shallowest reference allowed, and turning
  // to shorten the track is not available because the track is already the
  // great circle. The document does not invent a manoeuvre for this either, it
  // raises an alert. So this reports and does not pretend.
  double sTurnAzimuth = 0.0;
  if (rangeSolution_.margin < 0.0) {
    diagnostics_.energyState = EnergyState::High;
    if (entryRangeToGo > 0.0 && rangeSolution_.minRange > 0.0) {
      sTurnAzimuth = std::acos(std::clamp(entryRangeToGo / rangeSolution_.minRange, 0.0, 1.0));
      sTurnAzimuth = std::min(sTurnAzimuth, kSTurnAzimuthLimit);

      // Never build more lateral offset than the vehicle can still take out.
      // Reversed at the midpoint of the track left, an S at azimuth psi peaks at
      // half the track times sin psi, and the footprint already knows how much
      // crossrange this vehicle has in hand at this speed. This is the entry
      // equivalent of the document's RMINST inhibit, expressed as the vehicle's
      // own capability rather than as twenty nautical miles.
      const Footprint fp = reference_.footprint(speed, radius);
      if (fp.usableCrossrange > 0.0) {
        const double reach = 2.0 * fp.usableCrossrange / entryRangeToGo;
        sTurnAzimuth = std::min(sTurnAzimuth, std::asin(std::clamp(reach, 0.0, 1.0)));
      }
    }
    // At or past the range the terminal phase needs there is no track left to
    // stretch, so the S-turn stays at zero and handover owns the case.
  } else if (rangeSolution_.margin > 0.0) {
    diagnostics_.energyState = EnergyState::Low;
  } else {
    diagnostics_.energyState = EnergyState::Nominal;
  }

  const double dragRef = reference_.drag(speed, radius);
  const double altRateRef = reference_.altitudeRate(speed, radius);
  const double altAccelRef = reference_.altitudeAccel(speed, radius);

  // The phase only ever advances.
  //
  // phaseForVelocity ranks by how much of the drag ceiling the equilibrium glide
  // is using, and that ratio is no longer monotone now the ceiling carries a
  // dynamic pressure limit as well as a load factor one. Left alone the display
  // flickered between temperature control and equilibrium glide four times in a
  // single entry, which says nothing true about the flight and would send anyone
  // reading it looking for a fault that is not there.
  //
  // The Shuttle sequence is a sequence: each phase names which constraint has
  // taken over, and constraints do not hand back.
  const Phase suggested = reference_.phaseForVelocity(speed);
  // Preentry has to be named explicitly. Left in the catch-all it ranked above
  // everything else, so the ratchet held the vehicle in preentry for the whole
  // entry: the guidance was flying, commanding bank and tracking the reference,
  // while the display insisted nothing had started.
  const auto rank = [](Phase p) {
    return p == Phase::Preentry          ? 0
           : p == Phase::TemperatureControl ? 1
           : p == Phase::EquilibriumGlide   ? 2
           : p == Phase::Transition         ? 3
                                            : 4;
  };
  if (rank(suggested) >= rank(phase_)) phase_ = suggested;

  // Vertical force balance along the reference: the vertical component of lift
  // has to make up gravity less the centrifugal term, plus whatever vertical
  // acceleration the reference itself calls for.
  const double g = nav::gravity(planet_, radius);
  const double centrifugal = radius > 0.0 ? speed * speed / radius : 0.0;
  const double verticalDemand = g - centrifugal + altAccelRef;
  const double ldCosRef = dragRef > kMinDrag ? verticalDemand / dragRef : 0.0;

  // Feedback on what the vehicle is actually feeling. Closing the loop on
  // measured drag rather than predicted drag is the entire point of the method:
  // it absorbs atmosphere and vehicle errors the reference knows nothing about.
  const double dragError = state.dragAccel - dragRef;
  const double altRate = navSolution.altitudeRate;
  const double altRateError = altRate - altRateRef;

  // Both error terms subtract vertical lift when the vehicle is high on the
  // profile, and both gains are positive.
  //
  // Drag below reference means the vehicle is in air that is too thin, so it
  // has to come down: less vertical lift. dragError is negative there, so the
  // term is added.
  //
  // Altitude rate above reference means it is climbing relative to plan, which
  // again calls for less vertical lift. altRateError is positive there, so that
  // term is subtracted. Adding it instead drives the vehicle further above the
  // profile, which is a stable-looking sign error: the vehicle balloons, drag
  // collapses, and the range control saturates trying to compensate.
  // Integral on the drag error, because proportional alone leaves a standing
  // one and something downstream ends up paying for it.
  //
  // Measured on the entry of 2026-08-25: the drag sat about eight tenths of a
  // metre per second squared below the reference for the whole of the
  // temperature control phase and never came back. The range error still read
  // zero, which is what made it hard to see - the range loop was quietly
  // absorbing the bias by walking the profile scale up, from 1.03 to 1.17 in
  // seven minutes and still climbing. That works until the scale reaches its
  // limit of 1.8, and then the range error starts growing with nothing left to
  // absorb it.
  //
  // The scale is meant to move when the trajectory needs a different profile,
  // not to paper over a loop that cannot hold the profile it has. So the drag
  // loop takes its own bias out.
  //
  // The integral pole is placed a decade below the drag loop's own response, so
  // it cannot argue with the proportional term or with the altitude rate
  // damping. This is a candidate value like the two gains beside it and the
  // harness should score it.
  const double integralGain = 0.1 * params_.dragGain;

  // Only while the vehicle is ON the profile, not while it is still arriving at
  // it. This gate was set at the reference itself first time round, and that
  // was useless: during capture the error runs at eighty per cent of the
  // reference, comfortably inside such a gate, so the integrator swallowed the
  // whole approach. It then held ninety degrees of bank for four minutes, drove
  // the vehicle to fifty four kilometres where the angle of attack collapsed
  // again, took a drag spike of eight and a half metres per second squared and
  // was thrown back out to a hundred and twelve kilometres with the entry lost.
  //
  // A quarter of the reference is a band the vehicle only reaches once it is
  // genuinely tracking, which is the only time a standing error means anything.
  if (std::fabs(dragError) < 0.25 * dragRef) {
    dragIntegral_ += dragError * dt;
  } else {
    // Arriving, not tracking. Whatever was accumulated described a situation
    // that no longer holds - the same reasoning as the attitude loop's own
    // integrator, and the same mistake made twice in one day.
    dragIntegral_ = 0.0;
  }

  const double ldCosCmd = ldCosRef + params_.dragGain * dragError +
                          integralGain * dragIntegral_ -
                          params_.altRateGain * altRateError;

  // THE LEVER SWAP.
  //
  // Below the attitude hold Mach the attitude is free, so the energy is flown
  // with it and with the speedbrake, and the bank is the route's alone. Above
  // it nothing changes: the attitude is thermal protection - the owner's hard
  // limit - and bank is the only lever the drag loop has.
  //
  // Taken before the bank is computed rather than after, so that everything
  // below reads the commanded values and the diagnostics do not describe a
  // bank the vehicle was never asked for.
  const bool routeFlying =
      routeValid_ && state.groundSpeed < reference_.taemSpeed();
  if (routeFlying) {
    // Through the SAME authority clamp the drag path uses. The route's energy
    // loop trims attitude without knowing the dynamic pressure, and its trim
    // runs straight through the measured authority trough near twenty degrees;
    // delivered unclamped - as it was until the review of 2026-09-01 - the
    // pitch loop is asked for an attitude the table says it cannot hold.
    command.aoa = reference_.reachableAoa(state.aoa, routeAoa_, state.dynPressure);
    diagnostics_.aoaCeiling = command.aoa;
    command.speedbrake = routeSpeedbrake_;
    command.bank = routeBank_;
    commandedBank_ = routeBank_;
    diagnostics_.commandedBankMagnitude = std::fabs(routeBank_);
    diagnostics_.bankSign = routeBank_ >= 0.0 ? 1 : -1;
    // The reference is left describing the attitude actually commanded, so a
    // range prediction taken after this describes the trajectory the vehicle
    // will fly rather than one it might have flown.
    reference_.setFlightCondition(state.mass, command.aoa, state.mach, state.groundSpeed);
    return command;
  }

  // Convert the vertical lift-to-drag demand into a bank angle using the
  // lift-to-drag ratio the vehicle actually has at this Mach and attitude.
  const double ldAvailable =
      vehicle_.aero.liftToDrag(state.mach, command.aoa);
  double cosBank = 1.0;
  if (ldAvailable > 1e-6) cosBank = ldCosCmd / ldAvailable;
  cosBank = std::clamp(cosBank, std::cos(vehicle_.maxBankAngle), 1.0);
  double bankMagnitude = std::acos(cosBank);

  // Dynamic pressure is controlled with BANK, never with the angle of attack.
  //
  // The angle of attack on entry is the thermal protection attitude. Giving it
  // up to keep the nose under control trades the one thing the whole entry
  // exists to protect for a problem that has a proper actuator, and the proper
  // actuator is roll: less bank puts more of the lift vector vertical, the
  // descent slows, the density stops rising and the dynamic pressure comes down
  // by itself. The attitude stays on its schedule throughout.
  //
  // This replaces a protection that lowered the commanded angle of attack
  // instead. On 2026-08-25 it took forty degrees to six at Mach 22, which is
  // not a recovery, it is presenting the wrong surface to the flow at twenty
  // two times the speed of sound.
  //
  // The limit closes from the pressure the reference profile already respects,
  // three quarters of the measured attitude-holding figure, to wings level at
  // the figure itself. Between them the vehicle rolls out progressively, and
  // rolling out is exactly what arrests the descent.
  if (vehicle_.holdDynPressure > 0.0) {
    // On the dynamic pressure the vehicle is GOING to have, not the one it has.
    //
    // Rolling out does not change the dynamic pressure. It changes the vertical
    // acceleration, which changes the sink rate, which changes the density, and
    // only then the pressure. That chain takes tens of seconds, so a protection
    // that waits for the level to be reached has already lost.
    //
    // Measured on the 400 km flight of 2026-08-25: the relief rolled the vehicle
    // to wings level at 3496 Pa, having done everything it can do, and the
    // pressure went on rising to 3938 anyway because the descent was still
    // there. Both pitch effectors reached their stops and the attitude went
    // from forty degrees to eighteen. The protection was right and too late.
    //
    // The rate is analytic rather than differenced. With an exponential
    // atmosphere, q = rho V^2 / 2 gives
    //
    //     qdot / q = -hdot / H + 2 Vdot / V
    //
    // and both terms come from the state: hdot from the flight path angle, Vdot
    // from the drag the vehicle is already measuring.
    const double v = std::max(state.groundSpeed, 1.0);
    const double hdot = v * std::sin(state.fpa);
    const double g = nav::gravity(planet_, state.radius);
    const double vdot = -state.dragAccel + g * std::sin(state.fpa);
    const double scaleHeight = planet_.scaleHeight > 0.0 ? planet_.scaleHeight : 8425.0;
    const double qRate = state.dynPressure * (-hdot / scaleHeight + 2.0 * vdot / v);

    // How far ahead to look: the time rolling out would need to arrest the sink
    // it currently has. Rolling from the commanded bank to level frees
    // liftAccel (1 - cos bank) of vertical acceleration, and the sink divided by
    // that is the time it takes to stop descending. Derived from the state, not
    // chosen.
    double lead = kBankReliefMinLead;
    const double freed = state.liftAccel * (1.0 - std::cos(bankMagnitude));
    if (freed > 1e-3 && hdot < 0.0) {
      lead = std::clamp(-hdot / freed, kBankReliefMinLead, kBankReliefMaxLead);
    }

    const double predicted = state.dynPressure + std::max(qRate, 0.0) * lead;
    const double soft = kBankReliefStart * vehicle_.holdDynPressure;
    const double hard = vehicle_.holdDynPressure;
    if (predicted > soft && hard > soft) {
      const double into = std::clamp((predicted - soft) / (hard - soft), 0.0, 1.0);
      bankMagnitude = std::min(bankMagnitude, (1.0 - into) * vehicle_.maxBankAngle);
    }
  }

  updateBankSign(state, navSolution, sTurnAzimuth);

  // Rate limit towards the demand. The vehicle has ample roll authority, so
  // this limit is about smoothness and propellant, not about capability.
  const double target_ = bankSign_ * bankMagnitude;
  const double maxStep = vehicle_.maxBankRate * std::max(dt, 0.0);
  const double delta = target_ - commandedBank_;
  commandedBank_ += std::clamp(delta, -maxStep, maxStep);

  command.bank = commandedBank_;

  // The speedbrake, and only when everything else is spent.
  //
  // It was hard zero for the whole entry, which on the 400 km deorbit of
  // 2026-08-27 left four square metres of drag area stowed through 3697 samples
  // in which the vehicle was under its reference drag by 0.33 m/s2 on average.
  // Fully out at the dynamic pressures of that stretch it is worth 0.67 m/s2,
  // and it would have closed 2476 of those 3697 deficits on its own.
  //
  // Armed on the range solution rather than on the drag error, deliberately.
  // The drag error is the bank loop's own signal, and a second effector reading
  // the same error is two loops on one measurement - which is how a stable pair
  // becomes an oscillating one. requiredScale exceeding what the profile is
  // allowed to be scaled to is a different statement: it says the reference
  // itself cannot be made steep enough, so no amount of bank will do, and the
  // only remaining lever is more drag area. On the flight above that condition
  // held for 175 samples out of 19241, all of them in the last two minutes.
  //
  // Rate limited to the vessel's own airbrake travel so the command is one the
  // airframe can follow, and so a transient saturation cannot slam it.
  // NOT ABOVE THE ATTITUDE HOLD MACH. Ever.
  //
  // Up there the forty degrees is thermal protection, and holding it is the
  // pitch loop's whole job against a moment that grows with the dynamic
  // pressure. The speedbrake takes a share of that authority and gives back
  // drag the profile did not ask for.
  //
  // Measured on the Habana deorbit of 2026-09-01: the brake opened at 93 km,
  // Mach 27.5, and in the same samples the angle of attack broke to 46 degrees
  // against a commanded 40 - the only attitude excursion in the whole
  // hypersonic phase. It then sat at a median of 0.16 for the entire
  // hypersonic entry, and by Mach 4.8 the pitch loop was asking for 4.81 times
  // the authority the axis has, with more than ninety per cent of it demanded
  // in a quarter of all samples.
  //
  // It opened because the capture-zone height excess is measured against a
  // window that does not exist at 93 km - the ceiling reads its 40 km
  // placeholder, the excess comes out at fifty kilometres, and the brake goes
  // to the stop. The term was written for the endgame and was firing from the
  // entry interface.
  const bool attitudeIsThermalProtection =
      vehicle_.entryAoaHoldMach > 0.0 && state.mach >= vehicle_.entryAoaHoldMach;

  double speedbrakeWanted = 0.0;
  if (params_.maxProfileScale > 0.0 &&
      rangeSolution_.requiredScale > params_.maxProfileScale) {
    speedbrakeWanted = std::clamp(
        rangeSolution_.requiredScale / params_.maxProfileScale - 1.0, 0.0, 1.0);
  }

  // And on the capture zone's HEIGHT window, which is a different statement
  // again. The range term above says the ground track is too short for the
  // energy; this one says the energy is wrong for the PLACE the entry is about
  // to hand over, even though the range works out. Both are about energy the
  // bank cannot shed, and the brake is the only effector left for either.
  //
  // Measured on the owner's rendered Habana flight of 2026-08-31: handover on
  // the failsafe 15 km above the window ceiling with the range fine, the
  // alignment turn entered at 328 m/s against a 223 m/s holdable, and the
  // vehicle drew two circles across the final approach axis and met the ground
  // 17 km short. On an earlier headless flight of the same scenario the brake
  // sat stowed for all 2608 samples the vehicle spent above the ceiling.
  //
  // Full brake at half the excess that flight carried. CANDIDATE, to be scored
  // by the harness like every other gain.
  // And the zone excess only where the zone is a real window.
  //
  // At the entry interface it is not. The capture zone reports its height
  // ceiling as a 40 km placeholder when no window is open, so at 93 km the
  // excess comes out at fifty kilometres and this term goes straight to the
  // stop - which is exactly how the brake came to be open from Mach 27.5. The
  // term was written for the endgame; it may only speak there.
  if (!attitudeIsThermalProtection && zoneAvailable_ && zoneHeightExcess_ > 0.0) {
    constexpr double kZoneExcessFullBrake = 7500.0;  // [m]
    speedbrakeWanted = std::max(
        speedbrakeWanted, std::clamp(zoneHeightExcess_ / kZoneExcessFullBrake, 0.0, 1.0));
  }
  if (attitudeIsThermalProtection) speedbrakeWanted = 0.0;

  const double speedbrakeStep = kSpeedbrakeRate * std::max(dt, 0.0);
  commandedSpeedbrake_ +=
      std::clamp(speedbrakeWanted - commandedSpeedbrake_, -speedbrakeStep, speedbrakeStep);
  command.speedbrake = std::clamp(commandedSpeedbrake_, 0.0, 1.0);
  command.gearDown = false;
  command.valid = true;

  diagnostics_.reference = dragRef;
  diagnostics_.actual = state.dragAccel;
  diagnostics_.error = dragError;
  diagnostics_.commandedBankMagnitude = bankMagnitude;
  diagnostics_.rangeError =
      reference_.predictedRange(speed, reference_.taemSpeed(), radius) - entryRangeToGo;
  diagnostics_.rangeMargin = rangeSolution_.margin;
  diagnostics_.sTurnAzimuth = sTurnAzimuth;
  diagnostics_.aoaBias =
      command.aoa - scheduledAoa(vehicle_,
                                 reference_.taemSpeed() /
                                     (planet_.speedOfSoundSL > 0.0 ? planet_.speedOfSoundSL : 1.0),
                                 state.mach);
  return command;
}

double DragProfileGuidance::terminalInterfaceAltitude(const VehicleState &state) const {
  if (!started_) return 0.0;
  return reference_.referenceAltitude(reference_.taemSpeed(), state.radius);
}

Footprint DragProfileGuidance::footprint(const VehicleState &state) const {
  // The profile is asked at the state the vehicle is in, not at a nominal one,
  // so the window the burn aims into is the window this vehicle at this mass
  // and this attitude can actually fly.
  DragProfile probe = reference_;
  probe.setFlightCondition(state.mass, vehicle_.entryAoa,
                           state.mach > 0.0 ? state.mach : 20.0,
                           std::max(state.groundSpeed, 1.0));
  const double radius = planet_.meanRadius + entryInterfaceAltitude(state.mass);
  return probe.footprint(std::max(state.groundSpeed, reference_.taemSpeed() + 1.0), radius);
}

double DragProfileGuidance::entryInterfaceAltitude(double mass) const {
  // Where the vehicle first makes the drag the strategy needs before it will
  // close its loop, which is the honest definition of the interface: below it
  // the guidance has something to control with, above it there is nothing.
  //
  // Inverting D = rho V^2 S Cd / 2m for the density and then the exponential
  // atmosphere for the height. No round number appears, and on a planet with a
  // different scale height the answer moves with it.
  if (planet_.scaleHeight <= 0.0 || planet_.surfaceDensity <= 0.0) return 0.0;
  if (vehicle_.referenceArea <= 0.0) return 0.0;

  const double sound = planet_.speedOfSoundSL > 0.0 ? planet_.speedOfSoundSL : 340.0;

  // At the speed an entry arrives at, which is close enough to orbital that the
  // answer is insensitive to it: the density varies by a factor of e every
  // scale height, so a ten per cent speed error moves the interface by a fifth
  // of a kilometre.
  const double speed = 7500.0;
  const double cd = vehicle_.aero.drag(speed / sound, vehicle_.entryAoa);
  if (cd <= 0.0) return 0.0;

  // Wing loading, which is mass over area and is measured in kilogrammes per
  // square metre.
  //
  // This used to read max_wing_load out of the profile. That key is a
  // STRUCTURAL limit and the header says so in as many words - "[N/m^2]" - so
  // the expression put a force per unit area where the inversion of
  // D = rho V^2 S Cd / 2m needs a mass per unit area. For this vehicle the two
  // are 16000 and 15300/90 = 170, a factor of 94, and since the interface comes
  // out of a logarithm of the density that is H ln(94) = 38.3 km of altitude.
  // The burn was being aimed at an interface 38 km below the one the entry
  // guidance actually starts working at.
  //
  // The comment that was here argued mass could be skipped because it enters
  // only through a logarithm - true, and it is why a factor of two in mass costs
  // only 0.7 of a scale height - but it does not license substituting a
  // different physical quantity. Both callers hold a VehicleState, so the mass
  // is simply passed.
  const double wingLoading =
      vehicle_.referenceArea > 0.0 && mass > 0.0 ? mass / vehicle_.referenceArea : 1.0;
  const double density = 2.0 * wingLoading * params_.preentryDragThreshold /
                         (speed * speed * cd);
  if (density <= 0.0) return 0.0;
  return -planet_.scaleHeight * std::log(density / planet_.surfaceDensity);
}

bool DragProfileGuidance::handover(const VehicleState &state,
                                   const nav::NavSolution &navSolution) const {
  if (!started_) return false;

  (void)navSolution;

  // Slow enough AND in the zone. Both, and the conjunction is the point.
  //
  // What this replaces was "slow enough OR close enough", and the OR is what
  // let the speed branch fire wherever the vehicle happened to be: measured on
  // the shipped scenarios, at ranges between 800 and 3000 km from the runway,
  // each time handing the terminal phase a state it could not fly and calling
  // it an interface. A handover condition that cannot fail is not a condition.
  //
  // The range test goes with it. It was this strategy's own definition of "the
  // entry has nothing left to give", and the zone states that far better: it
  // knows the path home from where the vehicle is, on the heading it is on, at
  // the speed it is doing, and whether its height is one the terminal phase can
  // work with. A range alone knows none of those.
  if (state.groundSpeed <= reference_.taemSpeed() && (inZone_ || !zoneAvailable_)) return true;

  // The failsafe, and it is not a second opinion about the interface.
  //
  // Below this the entry cannot fly any slower - the reference profile ends at
  // the interface speed and there is no demand left to regulate - so staying in
  // entry guidance achieves nothing while the vehicle goes on losing energy.
  // Handing over late is not more conservative than handing over outside the
  // zone; it is the same failure with less height left to deal with it.
  //
  // Whoever owns the zone can see this fire, because it can only fire while the
  // membership it fed in was false. It is logged there rather than recorded
  // here, so that this stays a question and not a place that keeps notes.
  //
  // CANDIDATE at 0.85. A backstop rather than a tuning: the flight it fires on
  // has already failed to be delivered where it was promised, and the number
  // only decides how much of the remaining energy the terminal phase gets to
  // try with.
  constexpr double kFailsafeFraction = 0.85;
  return state.groundSpeed <= kFailsafeFraction * reference_.taemSpeed();
}

}  // namespace guidance
}  // namespace deorb

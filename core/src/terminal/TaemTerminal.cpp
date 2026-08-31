#include "deorb/core/terminal/TaemTerminal.h"

#include "deorb/core/terminal/ApproachSelector.h"

#include <algorithm>
#include <cmath>
#include <ios>
#include <sstream>
#include <vector>

namespace deorb {
namespace terminal {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kMinSpeed = 1.0;

// Wheel stop. Below this the vehicle is not rolling and the flight is over.
//
// Deliberately not kMinSpeed. They were the same number once and that is exactly
// why the stop was never detected: the test compared a speed floored at kMinSpeed
// against kMinSpeed. Half a metre per second is under a walking pace and above
// the numerical noise of a vehicle sitting on its wheels.
constexpr double kStoppedSpeed = 0.5;

// How long the vertical acceleration bias takes to settle.
//
// Long enough that one noisy difference of a differentiated signal cannot move
// it, short enough to act inside a flare that lasts about twelve seconds. Two
// seconds is about six samples at the rate the guidance runs.
//
// CANDIDATE. The number is a judgement; the bias it estimates is a measurement.
constexpr double kAccelBiasTime = 2.0;    // [s]

// And a hard bound on it, because it is a feedback path on a differentiated
// signal and one bad step must not be able to fly the vehicle. A metre per
// second squared is a tenth of a g and comfortably larger than the 0.394 that
// was measured.
constexpr double kAccelBiasLimit = 1.0;   // [m/s^2]

// --- What transfers from TM-104744 and what does not -------------------------
//
// The Shuttle document supplies two kinds of number. Dimensionless shape
// constants describe the response you want and carry over to any vehicle.
// Dimensional constants describe the Shuttle and carry over to nothing.
//
// Everything below is of the first kind. Everything of the second kind is
// derived in configure() from this vehicle's own limits.

// Damping of the vertical controller. Section 3.10 works out 0.9, just under
// critical, and explains that the gain ratio is held constant so the damping
// stays put as the frequency is scheduled.
constexpr double kVerticalDamping = 0.9;

// How many natural periods the integral is given to remove a standing altitude
// error, and how much of the load factor allowance it may spend doing it.
//
// ONE period, because the manoeuvre it has to work inside is about two.
//
// Three was chosen against the terminal area, which lasts long enough for it.
// The final straight does not: at its bandwidth of 0.136 rad/s a period is 46
// seconds, so three of them is 139 against an approach of about a hundred. An
// integral that reaches parity after the vehicle has landed removes nothing.
//
// Measured on 2026-08-26, and this is the state the whole loop settles into
// once its other faults are gone: the vehicle held twenty-nine metres below the
// glide slope while tracking the reference sink rate EXACTLY - the difference
// between the two rates was 0.35, 0.11, -0.06, -0.12 m/s and the error moved by
// nothing at all. Perfect rate tracking with a standing position error is what
// a second-order loop does when its proportional term is small, and it is the
// integral's entire job to remove it.
//
// The proportional term cannot be the answer here. Full authority is sized
// against eight hundred metres of error, so twenty-nine metres commands 3.6 per
// cent of it; sizing it against tens of metres instead would put the bandwidth
// at 1.2 rad/s, three times above the band the Shuttle flew this loop in and
// well into the airframe's own short period.
//
// A quarter of the allowance stays as the authority limit: enough to remove an
// offset of a few hundred metres while keeping what the integral can demand on
// its own well inside what the vehicle may pull.
constexpr double kVerticalIntegralPeriods = 1.0;
constexpr double kVerticalIntegralAuthority = 0.25;

// Damping of the alignment turn controller. Section 3.12 gives 1.5,
// deliberately overdamped: overshooting the spiral throws the vehicle off the
// centreline at the point where there is least room to recover.
constexpr double kTurnDamping = 1.5;

// Bank commanded per unit heading error while acquiring the alignment path,
// section 3.12. Dimensionless, so the resulting time constant follows from the
// vehicle's own speed: tau = V / (k g cos gamma).
constexpr double kAcquireHeadingGain = 2.5;

// Damping of the lateral loop on final. Critical, because the offset has to be
// gone by the threshold and there is no room to oscillate about it.
//
// Closing an offset and ending up parallel to the centreline is an S by
// construction: bank one way to build closure, the other way to kill it. A
// second order loop at this damping produces exactly that S, which is why no
// separate S-turn manoeuvre is needed here. Section 3.12 keeps its own S-turn
// for energy in the first phase, not for lateral offset on final.
constexpr double kPrefinalDamping = 1.0;

// Settling time of a critically damped second order response, in units of
// 1/wn. Standard property of the response, not a tuning choice: it is how the
// required frequency is turned into a number.
constexpr double kSettlingTimeConstants = 6.0;

// How far before the threshold the lateral offset has to be gone. Set by the
// project owner, 2026-08-27: the last two kilometres are flown wings level.

// Added to the rollout geometry to make the final straight long enough to
// settle on rather than merely long enough to roll out on. Asked for by the
// project owner, 2026-08-27.
// Moved to the vehicle profile on 2026-08-29 as final_straight_margin: what a
// vehicle needs belongs in its profile, not in the code.

// The attitude error at which the flare asks for everything the pitch axis has.
//
// The attitude loop sizes itself against fifteen degrees, which is right for
// the entry: the manoeuvres there are tens of degrees and there are minutes to
// fly them. The flare is three degrees of angle of attack and four seconds, and
// against a fifteen degree yardstick a three degree error asks for a fifth of
// the authority. Measured: commanded five degrees, achieved two and a third,
// with the elevator at twenty nine per cent and nothing saturated. There was
// authority; nothing asked for it.
constexpr double kFlareAttitudeError = 3.0 * kPi / 180.0;

// Lowest airspeed the guidance may fly, as a multiple of the speed at which the
// vehicle's own lift peak carries its weight in the bank it is holding. Squared
// it becomes a dynamic pressure ratio, which is the form the vertical channel
// works in, and it doubles as the hysteresis band of the recovery latch.
//
// PLACEHOLDER, and it must not be flown as if it were measured. TM-104744
// section 3.1 states the Shuttle floor dimensionally, 140 lb/ft2 against a 180
// to 275 reference. Turning that into a ratio needs the Shuttle's own wing
// loading and lift peak, which the document does not carry, so this is a
// reconstruction from outside the reference rather than a transcription of it.
// That it lands on the conventional approach margin is reassurance, not
// provenance. The harness has to sweep it.
//
// Which way it is wrong is visible: too high and the floor fights the alignment
// turn and the flare, too low and there is no room left to recover in.
constexpr double kStallSpeedMargin = 1.4;

// Speedbrake controller, proportional plus integral on dynamic pressure error,
// section 3.11. Normalised by the reference pressure so the gains are
// dimensionless.
constexpr double kSpeedbrakeProportional = 1.5;
constexpr double kSpeedbrakeIntegral = 0.10;

// Bank limits by phase, section 3.12. Fractions of the vehicle's own limit
// rather than the Shuttle's degrees.
constexpr double kBankLimitSTurn = 0.55;
constexpr double kBankLimitAcquire = 0.55;
constexpr double kBankLimitTurn = 0.70;
constexpr double kBankLimitPrefinal = 0.35;

// The alignment turn is entered when the vehicle is within ten per cent of the
// turn radius, section 3.9. Earlier gives a bank sign reversal, later an
// overshoot of the spiral.
constexpr double kTurnEntryMargin = 1.1;

// The turn may begin somewhat above the exactly-holdable speed, because the
// speed is still falling on the arc and the radius loop has the whole margin
// between the nominal bank and the limit to correct with. Ten per cent: at the
// measured entries of 214-226 m/s against a 223 m/s holdable this is the band
// the seven on-the-strip flights actually used. CANDIDATE.
constexpr double kTurnEntrySpeedMargin = 1.1;

// Alignment required to hand the final straight a vehicle it can fly. Thirty
// degrees is what the straight's second-order lateral loop arrests in the
// first quarter of the final distance at these speeds; the flown failure
// handed it a hundred, and that is a go-around, not a correction. CANDIDATE.
constexpr double kTurnExitHeadingGate = 30.0 * kPi / 180.0;

// What counts as already being on final at engagement: within this much of the
// axis, pointing within this much of it, inside the final straight. CANDIDATES.
// The lateral bound is what the pre-final loop can null comfortably in the
// final distance available; the heading bound is a few degrees, not a quadrant.
constexpr double kPrefinalLateralGate = 500.0;           // [m]
constexpr double kPrefinalHeadingGate = 15.0 * kPi / 180.0;

// Spiral resizing, section 3.8. The gain is the document's own filter constant;
// the deadband and the travel are ours, and all three are dimensionless, so
// they carry to another vehicle unchanged.
//
// Deadband as a fraction of the energy band: inside it the vertical loop and
// the speedbrake own the error. Two integrators chasing one error is how a
// limit cycle starts, so the radius only gets what the others have left.
// Deadband on the radius trim, as a fraction of the flare arc height. It keeps
// this loop and the vertical loop off the same metre without letting the turn
// hand the final approach an error it should have removed itself.
constexpr double kRadiusTrimDeadband = 0.1;
// How long the vehicle flies the shallow segment before touchdown.
//
// Long enough to be settled on it and short enough that the vehicle is not
// dragging itself in flat and low. Six seconds at approach speed is about a
// kilometre, and its top is then a few tens of metres, which is where a
// two-segment approach is supposed to meet its shallow leg.

// Load factor held back from the flare arc for the loop to correct with.
//
// Measured rather than chosen: on 2026-08-25 the loop tracked the arc to within
// five metres while exceeding the planned load by 0.16 g. A quarter of a g is
// that with margin, and it is a great deal less than the three quarters that
// reserving half the allowance was costing.

// Altitude error at which the flare loop asks for the whole load allowance, as
// a fraction of the height the flare begins at.
constexpr double kFlareErrorFraction = 0.1;

// Sink rate the ramp aims at, and the sink the vehicle touches down at.
//
// One metre per second, which is the BOTTOM of the one-to-four band the
// undercarriage is built for, asked for by the project owner.
//
// Two arguments for four used to stand here, stacked, and both are now wrong in
// their premise. They reasoned that a shallow arrival floats: crossing the
// threshold at seventeen and a half metres and descending at two and a half
// takes seven seconds and over a kilometre, and flown that way on 2026-08-25 the
// vehicle touched down three and a half kilometres along at 64 m/s. That was
// true of a channel that tracked a geometric line all the way to the ground.
//
// It no longer tracks one. Below thirty metres the channel holds a sink rate on
// a ramp latched from what the vehicle already has, and since 2026-08-27 the
// ramp's own required acceleration is fed forward, so the descent follows it
// instead of lagging behind it. Measured with all of that in place: touchdown
// 551 m past the threshold at 137.6 m/s with 1.77 m/s of sink. Firm arrivals
// were the price of a lag that has been paid off.
constexpr double kTouchdownSink = 1.0;  // [m/s]


// Height at which the vehicle stops flying the path and simply holds that sink.
//
// A plain number, deliberately, after two derived ones failed. Deriving it from
// the current sink rate makes the threshold depend on the quantity it controls
// and the rule chatters; latching that derivation freezes it at whatever the
// steep slope was doing and the vehicle floats the runway. A constant does
// neither: it cannot chatter because it does not move, and it cannot run away
// because it is bounded by construction.
//
// Thirty metres is the project owner's call. The shallow line at 132 m/s
// already produces 3.5 m/s of sink on its own, so the last thirty metres are
// where the difference between four metres per second and one and a half has to
// be made, and there is nothing below them to make it in.
constexpr double kSinkHoldHeight = 30.0;  // [m]

// The reference on final never asks for less sink than this. Not a target: a
// bound, so that no branch of the reference can flatten the approach out or
// turn it into a climb.
constexpr double kMinimumSink = 1.0;  // [m/s]

// Height below which the vertical channel stops and the attitude is simply
// held. Four seconds of flight at the sink rate the approach arrives with,
// which is long enough to settle and short enough that nothing can develop.

constexpr double kRadiusTrimGain = 0.8;     // [1/s], the filter of section 3.8
constexpr double kRadiusTrimTravel = 0.35;  // fraction of RF
// Below this much turn remaining, resizing has almost no lever on range and the
// 1/psi in the command grows without bound. Section 3.8 divides by the turn
// angle, which is exactly why it then has to be guarded.
constexpr double kRadiusTrimMinTurn = 0.5;  // [rad]

double median(double a, double b, double c) {
  return std::max(std::min(a, b), std::min(std::max(a, b), c));
}

}  // namespace

const char *TaemTerminal::legName(Leg leg) {
  switch (leg) {
    case Leg::STurn: return "S-TURN";
    case Leg::Acquire: return "ACQUIRE";
    case Leg::HacTurn: return "HAC TURN";
    case Leg::Prefinal: return "PREFINAL";
    case Leg::Flare: return "FLARE";
    case Leg::Rollout: return "ROLLOUT";
    case Leg::Stopped: return "STOPPED";
  }
  return "UNKNOWN";
}

bool TaemTerminal::configure(const VehicleProfile &profile, const PlanetModel &planet,
                             std::string &error) {
  std::vector<std::string> missing;
  if (!profile.validate(missing)) {
    error = "profile incomplete: " + missing.front();
    return false;
  }
  if (profile.aero.empty()) {
    error = "profile has no aerodynamic table";
    return false;
  }

  vehicle_ = profile;
  planet_ = planet;

  const double sound = planet.speedOfSoundSL > 0.0 ? planet.speedOfSoundSL : 340.0;
  const double g0 = planet.meanRadius > 0.0
                        ? planet.mu / (planet.meanRadius * planet.meanRadius)
                        : 9.81;

  geometry_ = DerivedGeometry{};
  geometry_.approachSpeed = profile.approachSpeed;
  geometry_.touchdownSpeed = profile.touchdownSpeed;
  geometry_.wheelBrakeSpeed = profile.wheelBrakeSpeed;

  // Approach attitude: the one that glides best, searched for in the table.
  const double approachMach = profile.approachSpeed / sound;
  geometry_.bestLiftToDrag = 0.0;
  geometry_.bestGlideAoa = profile.taemAoa;
  for (double candidate : profile.aero.aoaAxis()) {
    if (candidate <= 0.0) continue;
    const double ld = profile.aero.liftToDrag(approachMach, candidate);
    if (ld > geometry_.bestLiftToDrag) {
      geometry_.bestLiftToDrag = ld;
      geometry_.bestGlideAoa = candidate;
    }
  }

  const double cl = profile.aero.lift(approachMach, geometry_.bestGlideAoa);
  const double cdClean = profile.aero.drag(approachMach, geometry_.bestGlideAoa);
  if (cl <= 0.0 || cdClean <= 0.0) {
    error = "vehicle produces no lift at the approach attitude";
    return false;
  }

  // Outer glide slope: CHOSEN, and chosen so the speedbrake has authority both
  // ways around it.
  //
  // It used to be the equilibrium descent with the speedbrake fully out, which
  // makes the approach path a consequence of the drag polar rather than a path
  // the guidance flies. Two things follow from that and both were measured.
  //
  // The speedbrake has no authority left. Sitting on the fully extended
  // equilibrium means the only way to correct being low is to retract, and
  // being high cannot be corrected at all. In the entry of 2026-08-25 the
  // controller had in fact retracted the brake on final while the reference
  // still assumed it out, so the vehicle was holding a seventeen degree path
  // clean. It could only do that at nine tenths of a degree of angle of attack,
  // which is almost no lift, and it arrived at the flare sinking at fifty
  // metres per second with nothing in hand to arrest it.
  //
  // Halfway between the clean glide and the fully braked one is the path with
  // equal margin either side: extend to steepen, retract to shallow, and the
  // vehicle flies it at an attitude with lift to spare. For this glider that is
  // about thirteen degrees against the eight point eight it glides clean and
  // the seventeen it glides braked.
  const double brakeCd = profile.referenceArea > 0.0
                             ? profile.speedbrakeDragArea / profile.referenceArea
                             : 0.0;
  //
  // The half is now the profile's to set. It is a choice about the approach,
  // not a property of the vehicle, and the two are worth being able to vary
  // separately: the same glider flown steeper arrives faster, with more
  // dynamic pressure and a longer flare arc, at the cost of the speedbrake
  // having less left to steepen with.
  const double cleanSlope = std::atan(cdClean / cl);
  const double brakedSlope = std::atan((cdClean + brakeCd) / cl);
  const double fraction = std::clamp(profile.outerSlopeFraction, 0.0, 1.0);
  geometry_.outerGlideSlope = cleanSlope + fraction * (brakedSlope - cleanSlope);

  // A slope stated outright wins. The fraction cannot express a path steeper
  // than the braked equilibrium, and the approach this runway is lit for is
  // steeper than that.
  if (profile.outerGlideSlopeDeg > 0.0) {
    geometry_.outerGlideSlope =
        std::clamp(profile.outerGlideSlopeDeg * kPi / 180.0, 0.01, 0.45 * kPi);
  }


  // Alignment spiral. RF is the radius at rollout, from the turn the vehicle
  // can hold at approach speed.
  //
  // The bank is derived, not borrowed. Taking a fraction of the entry bank
  // limit was wrong twice over: the entry limit describes how far the vehicle
  // may roll to throw lift away at Mach 20, and the number that binds on
  // approach is the stall margin, not the roll authority.
  //
  // Banking raises the stall speed by 1/sqrt(cos bank). The approach is flown
  // at approach_speed and the vehicle must still be flying at
  // touchdown_speed, so the turn may bank until the margin between them is
  // exactly used up:
  //
  //   approach * sqrt(cos bank) = touchdown
  //
  // The stall speed itself cancels, which is the point: the profile does not
  // have to know a number nobody has measured. For DeltaGlider, 180 and
  // 150 m/s give 46 degrees and a 3.2 km circle, against the 63 degrees and
  // 1.7 km that came out of the borrowed limit.
  double turnBank = 0.5 * kPi;
  if (profile.approachSpeed > 0.0 && profile.touchdownSpeed > 0.0) {
    const double ratio = profile.touchdownSpeed / profile.approachSpeed;
    turnBank = std::acos(std::clamp(ratio * ratio, 0.02, 1.0));
  }
  turnBank = std::min(turnBank, profile.maxBankAngle);

  // The operational limit caps the physical one. The alignment turn happens a
  // couple of kilometres up and a few kilometres out, which is the base-to-final
  // turn of an ordinary approach, and the operator's ceiling on that turn is the
  // number that binds there whatever the wing could take.
  if (profile.approachBankLimit > 0.0) {
    turnBank = std::min(turnBank, profile.approachBankLimit);
  }
  geometry_.turnBankLimit = turnBank;

  const double turnSpeed = profile.approachSpeed;

  // That bank is the LIMIT. Sizing the circle on it puts the nominal turn hard
  // against the tightest turn the vehicle is allowed, which leaves the radius
  // loop no authority in one direction and none at all for the spiral trim: the
  // trim pulls the radius in by up to kRadiusTrimTravel, and from the limit
  // there is nowhere to pull to.
  //
  // So the limit sizes the SMALLEST circle that will ever be flown, and the
  // nominal is set back from it by exactly the trim travel:
  //
  //   R * (1 - travel) >= V^2 / (g tan(bank_limit))
  //
  // No free parameter: both numbers are already fixed elsewhere and this makes
  // them consistent instead of contradictory. For DeltaGlider it gives 4890 m
  // at 34 degrees and 1.21 g, with 12 degrees of bank still in hand.
  const double tightest = turnSpeed * turnSpeed / (g0 * std::tan(turnBank));
  const double travel = std::clamp(kRadiusTrimTravel, 0.0, 0.8);
  geometry_.hacRadius = tightest / (1.0 - travel);
  geometry_.turnBankNominal =
      std::atan(turnSpeed * turnSpeed / (g0 * std::max(geometry_.hacRadius, 1.0)));

  // R1 opens the spiral with turn angle, so the vehicle meets a wide circle and
  // rolls out on a tight one.
  //
  // How fast it should open is the one thing TM-104744 states dimensionlessly:
  // its I-loads, RF from 5000 to 14000 ft with R2 = 0.093 ft per square degree,
  // make the spiral 21 percent wider after half a turn whatever RF is. Matching
  // that ratio with the linear term gives R1 = 0.068 RF per radian.
  //
  // The half a radius per radian that was here before was invented, and it
  // quadrupled the circle over a full turn, which put the outer spiral over the
  // runway itself.
  geometry_.hacRadiusGain = 0.0684 * geometry_.hacRadius;
  // Twice the radius is what the rollout geometry needs. The margin is what the
  // approach needs, and it is not the same statement.
  //
  // Two radii is the distance the vehicle covers rolling wings level out of the
  // turn onto the centreline - a geometric minimum, and it was the whole of the
  // straight. Nothing in it was set aside for arriving somewhere in particular
  // by the time the flare starts, so the straight was long enough to roll out
  // on and no longer.
  //
  // That showed as the lateral loop: sized to the straight, it had the offset
  // gone only at the very end, so the vehicle was still correcting at the
  // moment of touchdown. Measured 2026-08-27 entering 1116 m off - 364 m at
  // 8 km, 167 at 6, 75 at 4, 34 at 2, and 14 m still there over the threshold.
  //
  // The margin is chosen, not derived, and it is stated as its own constant so
  // it can be read as a decision. Two kilometres, asked for by the project
  // owner: it raises the height at which the straight begins from 3675 m to
  // 4403 m on the twenty degree slope, and every reference that is a function
  // of finalDistance - the settling bandwidth, the reference dynamic pressure,
  // the alignment range - follows it without being touched.
  geometry_.finalDistance = 2.0 * geometry_.hacRadius + profile.finalStraightMargin;

  // Inner glide slope, from the energy the shallow segment actually has.
  //
  // Two things have to be true at once on that segment and the old formula
  // asserted neither: the vehicle has to REACH the runway, and it has to arrive
  // at touchdown speed rather than at whatever speed it happens to have. Both
  // are the same statement, because the segment is flown decelerating and the
  // deceleration is what buys the flatter path.
  //
  // Along the path, m dV/dt = m g sin(gamma) - D. At equilibrium on the clean
  // glide D equals W sin(gamma_clean), and the attitude barely changes between
  // the two shallow angles, so D/m is g sin(gamma_clean) throughout. Integrating
  // over the segment length L:
  //
  //   sin(gamma_inner) = sin(gamma_clean) + (V_td^2 - V_approach^2) / (2 g L)
  //
  // The first term is the equilibrium descent, the second is what giving up the
  // speed margin buys. No dynamic pressure appears and no factor is chosen.
  //
  // What this replaces was the energy height times fifteen hundredths divided
  // by a flare path length, with the fifteen hundredths unexplained. It
  // returned 2.6 degrees for this vehicle where the energy supports 4.25, so
  // the shallow segment as drawn was one the glider could not fly to the end
  // of: it would have run out of speed about a kilometre and a half short.
  {
    const double glideSink = std::sin(cleanSlope);
    const double margin = (profile.touchdownSpeed * profile.touchdownSpeed -
                           profile.approachSpeed * profile.approachSpeed) /
                          (2.0 * g0 * std::max(geometry_.finalDistance, 1.0));
    const double sinInner = std::clamp(glideSink + margin, 0.005, std::sin(cleanSlope));
    geometry_.innerGlideSlope = std::asin(sinInner);
  }

  // A stated shallow slope wins, for the same reason the steep one does.
  //
  // The derivation above answers "what slope can the shallow segment sustain",
  // and for this glider it answers 6.6 degrees. That is a defensible number and
  // a useless one to land on: at approach speed it is a sink rate of twenty
  // metres per second held to within thirty metres of the ground, which is
  // what the approach of 2026-08-25 flew and it arrived at the runway with the
  // whole of it still to remove.
  //
  // The Orbiter User Manual, section 12.8, states what this runway is lit for:
  // the VASI at the Shuttle Landing Facility is set for "a 1.5 degree slope
  // during the final flare up prior to touchdown". At approach speed that is a
  // sink of four and a half metres per second, which is a landing.
  if (profile.innerGlideSlopeDeg > 0.0) {
    geometry_.innerGlideSlope =
        std::clamp(profile.innerGlideSlopeDeg * kPi / 180.0, 0.002, geometry_.outerGlideSlope);
  }

  // Two aimed lines and the arc between them.
  //
  // Orbiter User Manual section 12.8 gives both aim points for this runway: the
  // PAPI, which is set for the twenty degree slope, stands about 2000 m IN
  // FRONT OF the threshold, and the VASI, set for one and a half degrees, is
  // 670 m BEHIND it. The steep approach is aimed short of the runway on
  // purpose. That is what makes the flare a transition between two lines rather
  // than a rescue from one.
  //
  // Aimed at the threshold instead, as this was, the steep line and the shallow
  // line share a zero and there is nothing between them to fly: the vehicle
  // arrives at the kerb still descending at the steep slope's rate. Flown on
  // 2026-08-25 it hit the ground five hundred metres short with forty metres
  // per second of sink.
  //
  // With both aim points stated the geometry is determined by one more number,
  // the height the flare begins at, and everything else follows:
  //
  //   the lines cross at   r0 = (steepAim tan g1 + aim tan g2) / (tan g1 - tan g2)
  //   the arc leaves the steep line at the stated height
  //   its radius is the distance from the crossing to that point over
  //   tan(half the turn), which is the standard fillet
  //   its load factor is V^2 / (g R) above one, and is a CONSEQUENCE
  {
    geometry_.steepAim = std::max(profile.steepAim, 0.0);
    geometry_.touchdownAim = std::max(profile.touchdownAim, 0.0);
    geometry_.flareEntry = std::max(profile.flareEntryHeight, 20.0);

    const double t1 = std::tan(geometry_.outerGlideSlope);
    const double t2 = std::tan(geometry_.innerGlideSlope);
    const double spread = std::max(t1 - t2, 1e-4);

    // Where the two lines cross, in range to the threshold and height.
    const double crossRange =
        (geometry_.steepAim * t1 + geometry_.touchdownAim * t2) / spread;
    const double crossHeight = (crossRange - geometry_.steepAim) * t1;

    // The arc leaves the steep line at the stated height.
    const double entryRange = geometry_.steepAim + geometry_.flareEntry / t1;
    const double along = std::hypot(entryRange - crossRange,
                                    geometry_.flareEntry - crossHeight);

    const double half = 0.5 * (geometry_.outerGlideSlope - geometry_.innerGlideSlope);
    geometry_.flareRadius = along / std::max(std::tan(half), 1e-4);

    geometry_.flareStart = entryRange;

    // Where the flare rejoins the shallow line, solved so the curve MEETS both
    // lines rather than merely starting near them.
    //
    // referenceAltitude builds the flare by running the path angle linearly in
    // range between the two tangent points, so its height at the top is fixed
    // by that integration and cannot also be chosen from a fillet construction.
    // Taking the symmetric fillet, as this did, left the two disagreeing by 22 m
    // and the reference stepped down by exactly that at the leg boundary: on
    // 2026-08-25 href went 816.0 to 806.5 in one cycle while the vehicle sat at
    // 789.3, putting it 17 m below a path it had been holding to within 4.
    //
    // Requiring the integrated height at flareStart to equal the steep line
    // there gives one equation in flareEnd:
    //
    //   entry = (end + aim) t2 + (start - end)(t1 + t2)/2
    const double mean = 0.5 * (t1 + t2);
    const double denom = t2 - mean;
    geometry_.flareEnd =
        std::fabs(denom) > 1e-6
            ? (geometry_.flareEntry - geometry_.touchdownAim * t2 - entryRange * mean) / denom
            : crossRange;

    // The solve assumes the shallow line as written; referenceHeight evaluates it
    // through a floor at zero. Whenever flareEnd comes back short of the shallow
    // line's own aim point the floor engages, the equation this solve enforced
    // no longer describes the curve that will be flown, and the arc joins a flat
    // stretch of ground instead of a descending line. That is a geometry the
    // vehicle cannot fly, so it is refused here rather than discovered in the
    // air. The other end is refused too: a flare that begins after the range it
    // was entered at is not an arc.
    if (geometry_.flareEnd + geometry_.touchdownAim <= 0.0 ||
        geometry_.flareEnd >= entryRange) {
      error =
          "flare geometry does not close: check flare_entry_height, the two glide "
          "slopes and the two aim points";
      return false;
    }

    const double v = std::max(profile.approachSpeed, 1.0);
    geometry_.flarePeakLoad = 1.0 + v * v / (g0 * std::max(geometry_.flareRadius, 1.0));
  }

  // Ground range this phase consumes, in two parts that behave differently.
  //
  // The alignment part is the spiral and the run down final. Half a turn is the
  // nominal rather than three quarters: a vehicle that arrives on the correct
  // side, which is what the approach selection is for, meets its circle roughly
  // abeam and flies about 180 degrees of it.
  //
  // The descent part is the whole interface altitude flown off on the outer
  // slope, and it is by far the larger of the two. It is not fixed here,
  // because the altitude the vehicle actually arrives at is not known until it
  // arrives. consumedRangeFrom() supplies it; this figure is the nominal for
  // callers that have nothing better.
  const double meanRadius = geometry_.hacRadius + 0.5 * kPi * geometry_.hacRadiusGain;
  geometry_.alignmentRange = kPi * meanRadius + geometry_.finalDistance;

  // Nominal interface altitude, for the one cycle before the entry has an
  // opinion. It is the height from which the alignment part of the approach
  // could itself be flown down the steep slope, which is the largest arrival
  // this geometry is sized for and therefore the conservative guess. No round
  // number, and it scales with the vehicle and the planet like everything else.
  const double nominalInterface =
      geometry_.alignmentRange * std::tan(geometry_.outerGlideSlope);
  geometry_.consumedRange = consumedRangeFrom(nominalInterface);

  // Lateral loop bandwidth on final, derived from the requirement that the
  // offset be gone BEFORE THE FLARE. A critically damped response settles in
  // about six over the natural frequency, so equating that to the time the
  // settling distance lasts at the approach speed fixes the frequency with
  // nothing left to choose.
  //
  // It used to be sized on the whole straight, which met the letter of "gone by
  // the threshold" and produced a vehicle still correcting at the moment of
  // touchdown. Measured 2026-08-27: entering the straight 976 m off the
  // centreline, the offset halved every 2.5 km and was 263 m at 6.3 km out,
  // 88 m at 2.8 km, 51 m at 1.2 km, and still 28 m at touchdown. That is not a
  // loop failing - six over 0.089 rad/s settles to two per cent of 976 m, which
  // is 19.5 m, so it did what it was asked. The requirement was wrong.
  //
  // The settle ends where the flare begins, so the flare, the threshold and the
  // touchdown are all flown with the wings level.
  //
  // This has moved twice. Sized on the whole straight it met the letter of
  // "gone by the threshold" and left the vehicle correcting at touchdown - 28 m
  // off, entering 976 m off. Moved to two kilometres before the runway it
  // reached 34 m at 2 km and 14 m over the threshold, entering 1116 m off,
  // which is better and still not gone. The flare entry is the last point at
  // which a bank angle is a normal thing to be holding, so that is where the
  // requirement belongs.
  //
  // Derived from flareStart rather than restated as its own number, because it
  // IS the flare entry and a second copy would drift away from it the first
  // time the flare geometry changes. kLateralSettleMargin is kept for the case
  // where the settle has to end short of the flare instead.
  //
  // The authority is there: the bank limit on final is 31.5 degrees and this
  // asks 25.5 for 250 m of offset. At the entry it saturates, which is correct -
  // 31.5 degrees is 6.0 m/s2 of lateral acceleration and closes a kilometre of
  // offset in 26 s, about 4.5 km of straight.
  //
  // The authority for it was already there and unused. The bank limit on final
  // is 31.5 degrees and the old loop asked for six for most of the straight;
  // the new one asks 25.5 degrees for 250 m of offset, which is inside the
  // limit, and at 250 m the vehicle is six kilometres out and 1.5 km up, where
  // that is an ordinary bank. At the entry both loops saturate - the recorded
  // command was already on the 31.5 limit - and 31.5 degrees is 6.0 m/s2 of
  // lateral acceleration, enough to close 976 m in 25 s, which is 4.5 km of
  // straight. The old loop spent 11.5 km of it.
  const double lateralSettlingDistance =
      std::max(geometry_.finalDistance - geometry_.flareStart, 1.0);
  const double finalTime = profile.approachSpeed > 0.0
                               ? lateralSettlingDistance / profile.approachSpeed
                               : 0.0;
  lateralFrequency_ = finalTime > 1.0 ? kSettlingTimeConstants / finalTime : 0.1;

  // Dynamic pressure held on the outer slope, from the approach speed and the
  // density where the approach actually spends its time.
  //
  // That height is the vehicle's own, not a round number. The speedbrake loop
  // works on the FINAL STRAIGHT, so the representative height is the midpoint
  // of that straight: from the flare up to where the vehicle rolls out, which
  // is finalDistance back along the steep slope.
  //
  // Taking the midpoint of the whole alignment range instead, spiral included,
  // put it at 5 km rather than 2, dropped the reference dynamic pressure by
  // thirty per cent, and left the vehicle 90 m/s slow at touchdown. The spiral
  // is flown at altitude and is not where this loop lives.
  const double approachHeight =
      geometry_.flareEntry +
      0.5 * geometry_.finalDistance * std::tan(geometry_.outerGlideSlope);
  const double approachDensity =
      planet.surfaceDensity > 0.0 && planet.scaleHeight > 0.0
          ? planet.surfaceDensity * std::exp(-approachHeight / planet.scaleHeight)
          : 1.2;
  geometry_.referenceDynPressure =
      0.5 * approachDensity * profile.approachSpeed * profile.approachSpeed;

  // Vertical loop bandwidth, derived rather than copied. A second order
  // controller answers an altitude error of Dh with a vertical acceleration of
  // wn^2 Dh, so requiring that to stay inside the load factor allowance for the
  // largest error worth correcting fixes the frequency:
  //
  //   wn <= sqrt( (n_max - 1) g / Dh_max )
  //
  // For DeltaGlider at 2.5 g and about 2 km of error this gives 0.086 rad/s, which
  // lands inside the Shuttle's own 0.054 to 0.179 range. Arriving there from
  // this vehicle's limits rather than copying the number is the point: a
  // vehicle with a different load factor allowance gets a different answer.
  // The largest error worth answering at full authority is the height the final
  // approach itself spans: from where the vehicle rolls out onto the steep line
  // down to where it leaves it for the flare. An error bigger than that means
  // the vehicle is not on the approach at all, and saturating there is right.
  //
  // Read out of the reference line rather than recomputed, so it cannot drift
  // away from the geometry it is supposed to describe.
  //
  // This used to be twenty flare heights, which was a multiplier chosen when
  // the flare began at about a hundred metres and which quietly became sixteen
  // kilometres when the transition was raised to eight hundred. Worse, the
  // height it multiplied was never assigned - flareAltitude sat at its declared
  // zero for the whole life of the file while six places read it - so the
  // product was twenty metres, and the loop ran at 0.858 rad/s against the
  // 0.086 this very comment derives. Ten times too fast, and outside the
  // Shuttle band cited below by a factor of five.
  const double allowance = std::max(vehicle_.maxLoadFactor - 1.0, 0.2) * g0;
  allowance_ = allowance;
  sizingAltitudeError_ =
      std::max(referenceAltitude(geometry_.finalDistance) - geometry_.flareEntry, 1.0);

  // The bandwidth is sized on FORCE, and the alternative was tried and refused.
  //
  // sqrt(allowance / sizingAltitudeError_) is the frequency at which the sizing
  // error consumes the whole load factor allowance. It says how hard to pull and
  // nothing about when to start, and the flown consequence is a controller that
  // pushes down until the error changes sign and only then pulls: on the Habana
  // approach of 2026-08-28 it dived to -61.0 degrees at 15.04 km and overshot to
  // 2729 m below the reference at 12.64 km.
  //
  // The lateral channel on the same approach holds the centreline to a few
  // metres, and it is derived the other way - from the requirement that the
  // offset be gone by the flare, so the frequency is the settling constants over
  // the time the straight lasts. That derivation was ported here on 2026-08-29
  // with the requirement the project owner stated: the height error gone by the
  // transition to the shallow slope. On this geometry it gives 0.109 rad/s
  // against 0.071.
  //
  // It flew better and it broke the load factor, so it is not here.
  //
  //   grid, force sized       mean 24.1  worst  84.5  peak 2.07 g
  //   grid, requirement sized mean 27.6  worst 207.2  peak 3.96 g
  //
  // The trajectory improved a great deal - the interface range miss fell from
  // 159.0 km to 66.3 and the crossrange from 174.7 km to 24.1 - and 192 of the
  // 207.2 is the penalty for exceeding three g. A structural limit is level six
  // of the concession order, which is the level called never, so the better
  // trajectory does not buy it.
  //
  // Tried twice, and the second attempt found where the load factor actually
  // comes from.
  //
  // The first refusal was blamed on the clamp bounding the wrong quantity, and
  // that was true and is fixed - aoaForVerticalAccel now bounds the total
  // aerodynamic load rather than the lift alone. It cost nothing, 24.1 to 24.0,
  // because at this bandwidth the loop never approaches the limit.
  //
  // With the clamp honest the bandwidth was raised again and STILL broke the
  // limit: 26.6 mean, 189.3 worst, peak 3.87 g. The peak is not the vertical
  // loop's at all. At that sample the limiter reads BACKSIDE, the commanded
  // attitude is exactly bestGlideAoa, and that branch sets command.aoa directly
  // without passing through aoaForVerticalAccel, so no bound in this function
  // can reach it.
  //
  // And the vehicle cannot hold what it is told there anyway. Dynamic pressure
  // is 43516 Pa against a measured pitch authority limit near 16546 Pa at five
  // degrees, so five is commanded and 0.95 is flown - and 0.95 degrees at that
  // pressure is already 3.87 g.
  //
  // Tried a third time after the load limit was made to apply to every branch,
  // which fixed the BACKSIDE bypass and improved the grid on its own from 24.0
  // to 20.3. The earlier pull still broke the limit - 23.0 mean, 143.1 worst,
  // peak 3.63 g - and worse than that, it also made the mean worse than leaving
  // it alone.
  //
  // The third attempt is what settled the question, because it showed the limit
  // cannot be met there by any command. At 43516 Pa the total aerodynamic load
  // passes three g at about ONE degree of angle of attack, which is why five
  // commanded and 0.95 flown still produced 3.87. To stay inside the limit the
  // vehicle would have to fly at nearly zero lift, which is not flying.
  //
  // Dynamic pressure and the load limit are simply incompatible at that point,
  // whatever the guidance does. So the vehicle must not be at that point, and
  // no amount of work on this loop can put that right. Steps 16 and 17 in
  // doc/rework-plan.md carry the numbers; the fix is step 9.
  verticalFrequency_ = std::sqrt(allowance / sizingAltitudeError_);
  // The same derivation at the scale of the final straight.
  finalFrequency_ = std::sqrt(allowance / std::max(0.125 * geometry_.flareEntry, 1.0));
  verticalDamping_ = kVerticalDamping;

  // The integral that turns the vertical channel from a PD into a PID.
  //
  // Derived, not tuned. A standing offset should be removed over a few periods
  // of the loop that is already there, so the integral gain is the proportional
  // gain divided by that time: Ki = wn^2 / T with T = kVerticalIntegralPeriods
  // natural periods. Faster and it fights the derivative term; slower and the
  // approach is over before it has acted.
  //
  // The limit is what makes it safe. The integral may command at most a share
  // of the load factor allowance, so it can remove a standing error but can
  // never on its own ask for a manoeuvre the vehicle is not allowed to make,
  // and it cannot wind up into one either.
  // Sized on whichever bandwidth the loop is USING, which is not always this
  // one. See integralGain() below.
  verticalIntegralLimit_ = kVerticalIntegralAuthority * allowance;

  // The flare gets its own bandwidth, and it has to.
  //
  // The frequency above is sized so that the whole approach's span of altitude
  // error uses the load factor allowance. That is right for the approach, where
  // errors are kilometres and there are minutes to remove them. It is hopeless
  // for the flare, which is one flare height from start to finish and lasts
  // about four seconds: at that bandwidth the loop asked for six and a half
  // metres per second squared where fourteen and a half were available and
  // needed, the vehicle pulled one and a quarter g out of two and a half, and
  // it arrived at the runway with its whole sink rate intact.
  //
  // The rule is the same rule, applied to the manoeuvre actually being flown:
  // full authority at ONE flare height of error rather than twenty, because in
  // the flare one flare height is the whole of it. That is a factor of the
  // square root of twenty on the frequency, and nothing else changes.
  // Sized on the ARC, because the arc is what has to be tracked.
  //
  // The rule everywhere else in this file is that a loop gets full authority at
  // the error it is meant to remove, and for the approach that error is a
  // height. The flare is not like that. It is a manoeuvre with a duration: the
  // reference slope swings from the steep angle to the shallow one in the time
  // it takes to fly the arc, and a loop slower than that swing cannot follow
  // it however much authority it has.
  //
  // Measured on 2026-08-25 with the frequency taken from the flare height: the
  // arc lasted 7.7 seconds and the loop's natural period was 23. The vehicle
  // went sixty-four metres under the reference, came back over it, and lost
  // seventy metres per second of airspeed ballooning; it touched down at 97 m/s
  // against a design of 150.
  //
  // One natural period per arc is the honest sizing. The arc is already flown
  // at half the load allowance, so the other half is what this loop has to
  // correct with, and correcting inside the manoeuvre is exactly what a period
  // equal to its duration buys.
  {
    // Full authority at a tenth of the flare, which is the same rule the
    // approach loop uses and the one this had stopped following.
    //
    // Sized as one natural period per flare it came to 0.275 rad/s, because the
    // flare now begins at eight hundred metres and lasts twenty-three seconds.
    // At that bandwidth an altitude error of forty-six metres asked for a tenth
    // of a g, so the vehicle fell steadily further behind the curve it was
    // supposed to be following: minus seventeen metres at entry, minus
    // forty-six a quarter of the way down, still growing.
    //
    // A loop is sized by the error it must remove, not by the length of the
    // manoeuvre. A tenth of the flare entry height is the error worth spending
    // the whole load allowance on.
    flareFrequency_ = std::sqrt(allowance /
                                std::max(kFlareErrorFraction * geometry_.flareEntry, 1.0));
  }

  // Publish the derived geometry. Every reconstruction of these numbers by
  // hand has been slightly wrong, and each time the wrong reconstruction
  // produced a confident and incorrect diagnosis of a flight.
  {
    std::ostringstream report;
    report.setf(std::ios::fixed);
    report.precision(1);
    report << "terminal geometry: outer " << geometry_.outerGlideSlope * 180.0 / kPi
           << " deg aimed " << geometry_.steepAim << " m short, inner "
           << geometry_.innerGlideSlope * 180.0 / kPi << " deg aimed "
           << geometry_.touchdownAim << " m past, flare from " << geometry_.flareEntry
           << " m between " << geometry_.flareStart << " m and " << geometry_.flareEnd
           << " m, radius " << geometry_.flareRadius << " m, peak "
           << geometry_.flarePeakLoad << " g, HAC radius " << geometry_.hacRadius
           << " m, final " << geometry_.finalDistance << " m";
    geometryReport_ = report.str();
  }

  error.clear();
  return true;
}

void TaemTerminal::reset(const VehicleState &state, const nav::NavSolution &navSolution,
                         const Target &target) {
  phase_ = Phase::Taem;
  captured_ = false;
  aboveGlideSlope_ = false;
  sinkHoldStarted_ = false;
  leg_ = Leg::Acquire;

  // ...unless the vehicle is already on the final straight.
  //
  // The alignment legs exist to bring a vehicle that is somewhere else onto the
  // extended centreline. Handed one that is ALREADY on it, pointing at the
  // runway and inside the rollout point, they plan a full circuit of a circle
  // it is standing inside, which is the one thing it must not do.
  //
  // Measured on 2026-08-26: placed ten kilometres from the threshold on the
  // centreline at two hundred metres per second, the phase went to HAC TURN and
  // published a reference altitude of 11503 m for a vehicle at 2944 m - a
  // reference for the ground track the long way round. It raised the nose to
  // five degrees, decelerated from 200 to 89 m/s and climbed.
  //
  // This is not only a test rig problem. A pilot who lines the vehicle up by
  // hand and then engages the autopilot is in exactly this state, and getting a
  // circuit of the cone for it is not a defensible answer.
  //
  // The three conditions are what "already on final" means and nothing more:
  // inside the rollout point, within the alignment circle's own radius of the
  // centreline, and pointing along the runway rather than across it.
  {
    const RunwayFrame frame = runwayFrame(state, target);

    // On final means ON FINAL, not "a straight line would be shorter".
    //
    // This used to compare the straight run against the path round the cone and
    // take the shorter, gated by |y| within a whole cone radius and a heading
    // within NINETY degrees. But the aligned path is longer than the straight
    // one BY CONSTRUCTION - the alignment is the surcharge - so the comparison
    // fired every time, and the gates behind it called six kilometres of offset
    // "on the centreline" and forty-three degrees of error "pointing in".
    // Measured on the Habana landing of 2026-08-30: PREFINAL took over 13.4 km
    // out with 43 degrees of heading error, had to turn it in 25 seconds,
    // overshot the axis to a kilometre and touched down 43 m left of it -
    // 18 m off a 50 m strip. The project owner's verdict on the comparison:
    // "це ж буде завжди" - and it will.
    //
    // On final is a state, not a length: inside the final straight, close to
    // the axis, pointing along it. The two bounds are CANDIDATES until flown,
    // and they are deliberately what the pre-final loop is sized to remove in
    // the distance available, not what it heroically almost removed once.
    const double headingError =
        std::fabs(nav::wrapPi(state.heading - target.heading));
    const bool insideFinal = frame.x > -geometry_.finalDistance && frame.x < 0.0;
    const bool onAxis = std::fabs(frame.y) < kPrefinalLateralGate;
    const bool alongAxis = headingError < kPrefinalHeadingGate;
    if (insideFinal && onAxis && alongAxis) {
      leg_ = Leg::Prefinal;
      phase_ = Phase::Approach;
    }
    startReport_ = "reset: x " + std::to_string(static_cast<int>(frame.x)) +
                   " y " + std::to_string(static_cast<int>(frame.y)) +
                   " final " + std::to_string(static_cast<int>(geometry_.finalDistance)) +
                   " hdgErr " + std::to_string(static_cast<int>(headingError * 180.0 / kPi)) +
                   " -> inside " + (insideFinal ? "1" : "0") +
                   " axis " + (onAxis ? "1" : "0") +
                   " along " + (alongAxis ? "1" : "0") +
                   " leg " + legName(leg_);
  }
  stopped_ = false;
  speedbrakeIntegral_ = 0.0;
  verticalIntegral_ = 0.0;
  verticalAccelBias_ = 0.0;
  lastVerticalSaturated_ = false;
  lastHdot_ = 0.0;
  lastVerticalAccel_ = 0.0;
  haveLastVertical_ = false;
  radiusTrim_ = 0.0;
  lastBank_ = 0.0;

  // The other three last-cycle latches, which returnCost reads and which reset()
  // did not touch. Left alone, the first S-turn decision of an engagement was
  // taken from an attitude and a speedbrake setting belonging to the PREVIOUS
  // descent and from a desired heading of due north - desiredHeadingLast_ zero
  // being a real bearing, not an absent one. Seeding it from the current heading
  // makes the return cost zero on the first cycle, which is the truth: a vehicle
  // has no way home to pay for until it has turned away from one.
  lastAoa_ = 0.0;
  lastBrake_ = 0.0;
  desiredHeadingLast_ = state.heading;
  speedRecovery_ = false;

  // Fallback only. The side is a choice between four approaches made against
  // the energy available and the wind at the runway, which is ApproachSelector's
  // job and needs the runway itself. Taking it from the sign of the lateral
  // offset, as this line does and as the whole of the terminal phase used to,
  // is not a choice at all: on a centreline arrival the offset is noise and the
  // circle lands wherever the noise points. This stands so that a caller that
  // never selects still gets a usable circle rather than none.
  const RunwayFrame frame = runwayFrame(state, target);
  if (!sideChosen_) hacSide_ = frame.y >= 0.0 ? 1 : -1;

  terminal_ = TerminalState{};
  diagnostics_ = Diagnostics{};
  diagnostics_.regulatedQuantity = "ALTITUDE";
  (void)navSolution;
}

TaemTerminal::RunwayFrame TaemTerminal::runwayFrame(const VehicleState &state,
                                                    const Target &target) const {
  RunwayFrame frame;
  const double radius = planet_.meanRadius + target.elevation;
  const double range = nav::greatCircleRange(state.lat, state.lon, target.lat, target.lon, radius);
  const double bearing = nav::greatCircleBearing(state.lat, state.lon, target.lat, target.lon);

  const double fromThreshold = nav::wrapPi(bearing + kPi - target.heading);
  frame.x = range * std::cos(fromThreshold);
  frame.y = range * std::sin(fromThreshold);
  frame.range = range;
  frame.headingError = nav::wrapPi(state.heading - target.heading);
  return frame;
}

double TaemTerminal::consumedRangeFrom(double interfaceAltitude) const {
  if (geometry_.outerGlideSlope <= 0.0) return geometry_.consumedRange;

  // The inverse of referenceAltitude, and it has to be exactly that.
  //
  // This used to add the whole alignment leg to the descent as though the
  // vehicle flew that leg level. The reference altitude, meanwhile, charges the
  // glide slope over the entire ground track including the spiral. Both
  // describe the same approach and they disagreed by the alignment leg times
  // the slope: 33.1 km at twenty degrees is 12.1 km of height.
  //
  // That difference is not an inaccuracy. It is the whole reason the vehicle
  // began every terminal phase eleven kilometres beneath a glide slope it was
  // then asked to hold: the entry delivered it at the range one formula asked
  // for, and the other formula then demanded an altitude that range had never
  // implied. Measured 2026-08-25, reference 34 423 m against 23 175 m flown, at
  // the first sample of the phase.
  //
  // So: work out the ground track the reference altitude implies for this
  // height, then take off the part of it the spiral spends going nowhere. What
  // is left is the straight line range the entry has to leave unflown, which is
  // the quantity the entry actually measures.
  const double groundTrack =
      geometry_.steepAim +
      std::max(interfaceAltitude, 0.0) / std::tan(geometry_.outerGlideSlope);

  // The spiral is a detour: it adds path without bringing the vehicle closer.
  // The run in and the final straight do both, so only the spiral comes off.
  // A constant, and it is WRONG in a way that has now been flown both ways.
  //
  // The subtraction converts the terminal phase's ground TRACK into the
  // straight line the entry measures, and the idea is right. The number is not:
  // the real detour depends entirely on which approach is flown. Measured from
  // the handover position of the Habana flight of 2026-08-29, the four
  // candidates are 3342 m, 3245 m, 55790 m and 51818 m - a spread of sixteen to
  // one, and a constant standing in for that is not an approximation of it.
  //
  // On that flight the chosen approach needed 3342 m and 21046 m was taken off,
  // so the handover fired 17.7 km CLOSER to the runway than the geometry
  // allowed: 76.3 km where 94.0 was available. That was not survivable. Landing
  // from 76.3 km needed an average lift-to-drag of 1.35 and this glider's worst
  // is 1.33, so the approach was lost two per cent before the terminal phase
  // ever received it.
  //
  // Removing the subtraction entirely was flown on 2026-08-29 and it landed the
  // vehicle, for the first time from orbit to wheel stop at that site:
  //
  //                            constant        removed
  //   handover                   76.3 km        98.0 km
  //   height error at handover  +13236 m       +10241 m
  //   lift-to-drag needed          1.35           1.71   (floor 1.33)
  //   steepest dive               -61.1 deg      -24.0 deg
  //   overshoot below the path   -2776 m         -408 m
  //   peak load factor             4.38 g         2.80 g
  //   touchdown                  did not land    +572 m, 1 m off centre
  //
  // And it cost the dispersion grid its whole margin: mean 20.3 to 114.6. Those
  // cases arrive near the energy they need, and twenty-one kilometres of extra
  // range is as harmful to them as its absence was to Habana. Zero is a
  // constant too.
  //
  // So it stays as it was until the real detour is routed in, which is step 9.
  // plan::approachDetour already computes it and nothing reads it yet.
  //
  // It used to take off pi times the mean radius - 21046 m on the Habana
  // geometry - to convert the terminal phase's ground TRACK into the straight
  // line the entry measures. The idea is right and the number is not: the real
  // detour depends entirely on which approach is flown. Measured from the
  // handover position of the flight of 2026-08-29, the four candidates come out
  // at 3342 m, 3245 m, 55790 m and 51818 m. A constant standing in for a
  // quantity that spans sixteenfold is not an approximation of it.
  //
  // On that flight the chosen approach needed 3342 m and 21046 m was taken off,
  // so the handover fired 17.7 km CLOSER to the runway than the geometry
  // allowed: at 76.3 km where 94.0 km was available. And 76.3 km was not
  // survivable. Landing from there needed an average lift-to-drag of 1.35 and
  // this glider's worst is 1.33 - two per cent short, so the approach was
  // already lost when the terminal phase received it.
  //
  // The real detour when somebody has computed it, the old constant otherwise.
  //
  // Everything above is why: the constant is wrong for every approach, and on
  // the Habana flight of 2026-08-29 it was wrong by 17.7 km in the direction
  // that made the approach unflyable. plan::approachDetour computes the true
  // figure from the runway, the approach and the position, and the autopilot
  // now passes it in every cycle of the entry.
  const double meanRadius = geometry_.hacRadius + 0.5 * kPi * geometry_.hacRadiusGain;
  const double spiral = approachDetour_ >= 0.0 ? approachDetour_ : kPi * meanRadius;
  return std::max(groundTrack - spiral, geometry_.flareStart);
}

double TaemTerminal::rolloutRadius() const {
  return std::max(geometry_.hacRadius + radiusTrim_, 1.0);
}

double TaemTerminal::spiralRadius(double turnAngle) const {
  return rolloutRadius() + geometry_.hacRadiusGain * std::max(turnAngle, 0.0);
}

void TaemTerminal::updateRadiusTrim(const RunwayFrame &frame, const VehicleState &state,
                                    double altitudeError, double deadbandHeight,
                                    double turnAngle, double dt) {
  if (dt <= 0.0) return;
  if (leg_ != Leg::HacTurn || turnAngle < kRadiusTrimMinTurn) {
    // Only during the alignment turn, section 3.7 note 2. Before it the
    // acquisition leg is still free to lengthen or shorten the run in, and
    // after rollout there is no turn left to resize.
    return;
  }

  // The quantity is the ALTITUDE error, and the deadband is a height.
  //
  // This trimmed on the energy error against half the energy corridor, and both
  // halves of that were wrong for what the turn is for. The turn exists to
  // deliver the vehicle onto its glide slope, and a vehicle is on its glide
  // slope when its HEIGHT is right; energy differs from height by the speed
  // term, and the speed is the speedbrake's business, not the radius's. Worse,
  // half the energy corridor is about a kilometre on this approach, so the trim
  // did nothing at all until the error passed a kilometre and the vehicle rolled
  // out two to three hundred metres off its slope every time, leaving the final
  // straight to chase an error the turn should never have handed it.
  //
  // The deadband stays, because two loops working the same metre fight, but it
  // is now a height the final approach can absorb rather than a fraction of a
  // corridor that describes the whole descent.
  double excess = 0.0;
  if (altitudeError > deadbandHeight) {
    excess = altitudeError - deadbandHeight;
  } else if (altitudeError < -deadbandHeight) {
    excess = altitudeError + deadbandHeight;
  }

  // Ground track that absorbs it, on the slope the approach is flown at. This
  // is section 3.8's derivation with the vehicle's own glide slope in place of
  // the Shuttle's 15 degrees, which is derived here and assumed there.
  const double slope = std::tan(geometry_.outerGlideSlope);
  const double rangeWanted = slope > 0.0 ? excess / slope : 0.0;

  // How much range a metre of radius actually buys, measured rather than assumed.
  //
  // This divided by turnAngle, which is TM-104744's 1/psi and is correct for the
  // geometry that document describes: a circle whose CENTRE is pinned, where
  // growing the radius lengthens the arc by psi per metre and nothing else
  // moves. This file does not have that geometry. predictedRange places the
  // centre at rolloutRadius() abeam the rollout point, so growing the radius
  // moves the centre as well, and the run-in shortens by very nearly as much as
  // the arc lengthens. The true sensitivity is several times smaller than psi
  // and, over the last third of the turn, changes sign - which turns the trim
  // from a slow corrector into a slow divergence.
  //
  // So it is not assumed. The same function that produces the range is asked
  // twice, a metre either side of the current radius, and the difference is the
  // lever. Nothing can drift out of agreement with it because it IS it.
  const double probe = 1.0;
  double angleUp = 0.0, radiusUp = 0.0, angleDown = 0.0, radiusDown = 0.0;
  const double saved = radiusTrim_;
  radiusTrim_ = saved + probe;
  const double rangeUp = predictedRange(frame, state, angleUp, radiusUp);
  radiusTrim_ = saved - probe;
  const double rangeDown = predictedRange(frame, state, angleDown, radiusDown);
  radiusTrim_ = saved;
  const double lever = (rangeUp - rangeDown) / (2.0 * probe);

  // A lever too small to act through is one the trim must not divide by. Below
  // it the turn has no purchase left on the range and the right answer is to
  // leave the radius alone, which is what the document's own 1/psi was reaching
  // for when it said that late in the turn there is little turn left to buy
  // anything with.
  constexpr double kMinTrimLever = 0.2;
  const double command = std::fabs(lever) > kMinTrimLever ? rangeWanted / lever : 0.0;

  const double travel = kRadiusTrimTravel * geometry_.hacRadius;
  const double wanted = std::clamp(command, -travel, travel);

  // First order towards it, so the circle the lateral loop tracks never steps.
  // That loop closes on radius; a step in the radius is a step in its error.
  const double alpha = std::min(kRadiusTrimGain * dt, 1.0);
  radiusTrim_ += alpha * (wanted - radiusTrim_);
  radiusTrim_ = std::clamp(radiusTrim_, -travel, travel);
}

double TaemTerminal::predictedRange(const RunwayFrame &frame, const VehicleState &state,
                                    double &turnAngle, double &turnRadius) const {
  // Once the alignment turn is behind the vehicle the range is simply the
  // distance to the threshold, and the spiral must drop out of it entirely.
  //
  // This is not a shortcut, it is the fault that made the vehicle float over
  // the runway. The remaining sweep is wrapTwoPi(rollout - vehicle), and one
  // cycle after passing the rollout radial that difference goes slightly
  // negative and wraps to just under a full turn. Measured: the sweep went from
  // 20 degrees to 351 in a single cycle, the predicted range gained a whole lap
  // of the cylinder, and the energy error jumped from +630 m to -13873 m. The
  // guidance then spent the entire final approach believing it was fourteen
  // kilometres low on energy, held the nose up, kept the speedbrake stowed and
  // arrived over the threshold 2.4 km high.
  //
  // TM-104744 has the same switch and says why it was added: the direct range
  // algorithm "used to start with the last guidance phase (3), but as part of
  // the OTT modifications, this start was delayed until XCIR < DR4 to provide a
  // smooth range calculation transition".
  // The leg no longer decides this. The GEOMETRY does, further down, and the
  // wrap is killed where it happens instead of being fenced off by a leg name.
  //
  // Keying it on the leg produced a step, because the leg changes while there is
  // still turn left to fly. Measured on the 400 km deorbit of 2026-08-27: at the
  // boundary the spiral branch returned 17053 m and frame.range was 14468, a
  // step of -2585 m in one cycle, which took the published reference height down
  // 713 m and flipped the tracking error from -299 m to +412 m.
  //
  // The two expressions are not discontinuous by themselves. With the vehicle
  // exactly ON the spiral at the rollout sweep they agree to under a metre. The
  // step is made by the vehicle being OFF the spiral and by the clamp below.

  // Ground track predictor, section 3.7. Range the long way: to the alignment
  // spiral, around it, and down final. Using straight line distance instead
  // makes every reference profile wrong by the length of the turn, which is
  // most of the terminal phase.
  // The centre moves with the radius, keeping the spiral tangent to the
  // centreline at rollout. The Shuttle pins its centre instead and lets the
  // rollout point drift off the centreline; holding the tangency costs nothing
  // here and leaves prefinal with only the errors it is meant to have.
  const double centreX = -geometry_.finalDistance;
  const double centreY = hacSide_ * rolloutRadius();
  const double toCentreX = centreX - frame.x;
  const double toCentreY = centreY - frame.y;
  const double distanceToCentre = std::sqrt(toCentreX * toCentreX + toCentreY * toCentreY);

  // Turn angle still to fly: the angle from the vehicle's radial to the rollout
  // radial, measured the way the vehicle turns.
  const double vehicleRadial = std::atan2(frame.y - centreY, frame.x - centreX);
  const double rolloutRadial = std::atan2(0.0 - centreY, -geometry_.finalDistance - centreX);
  // Direction matters and getting it backwards costs the complement of the
  // turn, not a small error.
  //
  // At the rollout point the vehicle is at radial -pi/2 from the centre and
  // heading along the runway. Differentiating the circle there shows the
  // heading points along +x when the radial angle is INCREASING, so flying
  // forward means the radial increases and a vehicle still to arrive sits at a
  // smaller angle. The turn remaining is therefore rollout minus vehicle for a
  // right-hand cone, and the reverse for a left-hand one.
  //
  // Written the other way round it returns 270 degrees where the answer is 90,
  // which inflates the predicted range by tens of kilometres and quietly
  // corrupts every reference downstream of it.
  double sweep = hacSide_ > 0 ? rolloutRadial - vehicleRadial : vehicleRadial - rolloutRadial;
  // Wrapped into one revolution, which is correct for this geometry and is a
  // silent wrong answer rather than an error if it ever stops being.
  //
  // Nothing here can express a turn of more than 360 degrees. A vehicle needing
  // 450 would be told 90, and the range around the spiral would come out short
  // by a whole circumference - about 38 km at this radius - with every reference
  // downstream quietly built on it.
  //
  // Measured 2026-08-27, so the margin is known rather than assumed: the
  // alignment turn sweeps 176 degrees and spends 6.89 km of altitude, which is
  // 14.1 km per full revolution at this radius and bank. The turn is entered at
  // about 10.9 km. One whole revolution therefore does not fit, let alone two,
  // and the energy a second one would absorb has to be spent upstream where the
  // drag profile and the S-turn have the time and the corridor for it. The
  // in-flight knob for an energy error here is the spiral radius trim, which is
  // the mechanism TM-104744 uses and which this file already implements.
  sweep = nav::wrapTwoPi(sweep);

  // Past the rollout radial the difference goes slightly negative and wraps to
  // just under a full turn. That is the fault the leg gate used to fence off,
  // and this is the place to kill it: a sweep of nearly a whole revolution is
  // not a turn this geometry can express.
  //
  // The measured alignment turn is 176 degrees and one revolution costs 14.1 km
  // of height against about 10.9 km available at entry, so a turn of more than
  // 270 degrees cannot be flown and can only be the wrap. wrapPi is the tempting
  // one-liner and is too tight: it leaves four degrees of margin over the
  // measured turn, this leaves ninety-four.
  if (sweep > 1.5 * kPi) sweep = 0.0;

  turnAngle = sweep;
  turnRadius = spiralRadius(sweep);

  // Around the spiral: the integral of R dpsi over the remaining sweep.
  const double aroundSpiral =
      rolloutRadius() * sweep + 0.5 * geometry_.hacRadiusGain * sweep * sweep;

  // Straight to the spiral from where the vehicle is, along the TANGENT.
  //
  // This priced the run-in as the radial gap, distanceToCentre - turnRadius,
  // and measured the sweep from the vehicle's own radial. Neither is the path
  // the vehicle flies: it flies the tangent and joins the circle at the tangency
  // point, so the straight is sqrt(d^2 - r^2) and the arc is shorter than the
  // vehicle's own radial by acos(r/d).
  //
  // The two errors pull opposite ways and do not cancel. At ten kilometres out
  // with a six kilometre circle the radial gap is 4.0 km against a tangent of
  // 8.0, understating the straight by four; and the extra sweep is
  // 6 * acos(0.6) = 5.6 km, overstating the arc by more. Net, the prediction was
  // about a kilometre and a half long, and every reference on the approach is a
  // function of it.
  //
  // Inside the circle there is no tangent and no correction: the vehicle is
  // already within the turn and flies to it directly.
  const bool outside = distanceToCentre > turnRadius;
  const double toSpiral =
      outside ? std::sqrt(distanceToCentre * distanceToCentre - turnRadius * turnRadius)
              : 0.0;
  const double tangencyOffset =
      outside ? std::acos(std::clamp(turnRadius / distanceToCentre, -1.0, 1.0)) : 0.0;
  // When the tangency point lies BEYOND the rollout point there is no spiral
  // left to fly, and the answer is the direct range.
  //
  // The clamp that used to be here guarded the arc and left the straight
  // unguarded, which is the whole of the step. Once the remaining sweep is small
  // - and small is the definition of the boundary, the leg used to switch at
  // 3.87 degrees - any lateral offset over about r psi^2 / 2, which is nine
  // metres, drives tangencyOffset past sweep. arcSweep clamped to zero but
  // toSpiral went on charging the full length of a tangent whose tangency point
  // is already behind the runway threshold, and then finalDistance was added on
  // top of it. The last stretch was counted twice.
  //
  // Measured at the recorded boundary state: sweep 3.87 deg against a
  // tangencyOffset of 36.4, arcSweep clamped to zero, and the branch returned
  // 2955 + 0 + 14098 = 17053 m where the direct range was 14468. The error grows
  // with the offset - 0.7 m at zero, 177 m at 25, 624 m at 100, 1752 m at 500 -
  // which is why it appeared as the vehicle's lateral tracking got worse rather
  // than as a constant bias somebody would have noticed.
  const double arcSweep = sweep - tangencyOffset;
  if (arcSweep <= 0.0) {
    turnAngle = 0.0;
    turnRadius = rolloutRadius();
    (void)state;
    (void)aroundSpiral;
    return frame.range;
  }

  const double aroundTangency =
      rolloutRadius() * arcSweep + 0.5 * geometry_.hacRadiusGain * arcSweep * arcSweep;

  (void)state;
  (void)aroundSpiral;
  return toSpiral + aroundTangency + geometry_.finalDistance;
}

double TaemTerminal::referenceAltitude(double predicted) const {
  // One definition, in HacGeometry, so the path that is flown and the path the
  // approach is chosen against cannot drift apart. They did, by 9591.6 m at
  // every range beyond 30.5 km.
  return referenceHeight(hacGeometry(), predicted);
}

double TaemTerminal::referenceAltitudeRate(double predicted, double speed, double fpa) const {
  // The gradient of the path times the rate the range closes, which is the
  // ground speed. This used to be -speed * sin(slope), which is the sink rate of
  // a vehicle already flying the path rather than the path's own gradient. The
  // difference is six per cent at twenty degrees, and the sign of the confusion
  // matters more than the size: at the terminal handover the vehicle was doing
  // 739 m/s, the expression returned -253 m/s of demanded sink, the vehicle was
  // sinking at 111, and the rate term of the loop then commanded nose down while
  // the vehicle was thirteen kilometres BELOW its reference.
  //
  // Times the HORIZONTAL component of the speed, because that is the rate the
  // range closes at. The slope is a gradient in range, so the reference height
  // falls at (dh/dr)(dr/dt), and dr/dt is V cos(fpa), not V.
  //
  // Using the whole speed overstates the reference sink by 1/cos(fpa), which on
  // the twenty degree line is six per cent - about four metres per second. That
  // is small and it is fatal, because it is a CONSTANT bias: the loop tracks the
  // stated rate faithfully, the vehicle therefore descends a little faster than
  // the line it is chasing, and the height error settles wherever the
  // proportional term happens to balance the lie instead of going to zero.
  //
  // Measured on 2026-08-26: the vehicle sank 3.7 m/s SLOWER than the published
  // reference and its height error stayed at eleven metres for the whole
  // approach. Kinematically impossible - closing at 3.7 m/s for eighteen
  // seconds is thirty-six metres - and the difference is exactly this factor.
  return -speed * std::cos(fpa) * referenceSlope(hacGeometry(), predicted);
}

double TaemTerminal::referenceDensity(double height) const {
  if (planet_.surfaceDensity <= 0.0 || planet_.scaleHeight <= 0.0) return 1.225;
  return planet_.surfaceDensity * std::exp(-std::max(height, 0.0) / planet_.scaleHeight);
}

double TaemTerminal::referenceSplitAltitude(double predicted) const {
  // How the reference energy is split between height and speed.
  //
  // referenceEnergy says how much energy the vehicle should have at a range.
  // It does not say how much of it should be height. The channel used to assume
  // all of it bar a fixed head of approachSpeed^2/2g, which is 1650 m for this
  // vehicle at every range - so at 125 km it asserted the vehicle should be at
  // 44.7 km doing 180 m/s. That is 486 Pa, a fifth of this vehicle's own stall
  // floor. No vehicle has ever been in that state and none ever will be.
  //
  // The missing condition is the dynamic pressure. A vehicle on the reference is
  // flying at the reference dynamic pressure, so height and speed are not free:
  //
  //     h + q_ref / (rho(h) g) = E_ref(r)
  //
  // one equation, one unknown. At the measured instant it gives 24.7 km against
  // the 44.7 the old expression asserted, which turns a thirteen kilometre
  // deficit into a six kilometre surplus - and a surplus is what the vehicle
  // actually had, as the speedbrake sitting fully out for the whole of TAEM
  // was saying at the time.
  //
  // At the far end it agrees with the glide slope by construction: at the
  // rollout point the two are within a hundred metres of each other, which is
  // what makes the capture continuous rather than a step.
  const double energy = referenceEnergy(predicted);
  const double g0 = planet_.meanRadius > 0.0
                        ? planet_.mu / (planet_.meanRadius * planet_.meanRadius)
                        : 9.81;
  const double q = geometry_.referenceDynPressure;
  if (q <= 0.0 || g0 <= 0.0) return referenceAltitude(predicted);

  // The left side rises monotonically in h - height directly, and the velocity
  // head too, because thinner air needs more speed for the same pressure. So a
  // bisection cannot miss and needs no derivative.
  double low = 0.0;
  double high = std::max(energy, 1.0);
  for (int i = 0; i < 60; ++i) {
    const double mid = 0.5 * (low + high);
    const double total = mid + q / (referenceDensity(mid) * g0);
    if (total > energy) {
      high = mid;
    } else {
      low = mid;
    }
  }
  return 0.5 * (low + high);
}

double TaemTerminal::referenceSplitSpeed(double predicted) const {
  const double h = referenceSplitAltitude(predicted);
  const double rho = referenceDensity(h);
  if (rho <= 0.0 || geometry_.referenceDynPressure <= 0.0) return geometry_.approachSpeed;
  return std::sqrt(2.0 * geometry_.referenceDynPressure / rho);
}

double TaemTerminal::referenceSplitAltitudeRate(double predicted) const {
  // Along the reference, not along the vehicle. dh/dt = (dh/dr)(dr/dt), and the
  // range closes at the REFERENCE ground speed, not at the vehicle's.
  //
  // Taking the vehicle's speed is what made the old rate term a function of its
  // own error: a vehicle arriving fast was told to sink proportionally faster,
  // which it did, which made it faster still.
  const double step = 50.0;
  const double a = referenceSplitAltitude(std::max(predicted - step, 0.0));
  const double b = referenceSplitAltitude(predicted + step);
  const double slope = (b - a) / (2.0 * step);
  // The horizontal component again: the range closes at V cos(gamma), and the
  // reference path angle here is atan(slope).
  const double v = referenceSplitSpeed(predicted);
  return -slope * v / std::sqrt(1.0 + slope * slope);
}

double TaemTerminal::referenceEnergy(double predicted) const {
  // Energy over weight along the reference: the reference altitude plus the
  // velocity head the approach speed represents. E/W = h + V^2/(2g), section
  // 2.0.
  const double g0 = planet_.meanRadius > 0.0
                        ? planet_.mu / (planet_.meanRadius * planet_.meanRadius)
                        : 9.81;
  const double head = geometry_.approachSpeed * geometry_.approachSpeed / (2.0 * g0);
  return referenceAltitude(predicted) + head;
}

double TaemTerminal::integralGain(double wn) const {
  // The integral has to be sized on the SAME bandwidth as the terms beside it.
  //
  // It used to be computed once, from the terminal area's bandwidth, and then
  // used on the final straight as well - where the loop runs at 0.136 rad/s
  // rather than 0.0716. Since the gain goes as the cube of the frequency, that
  // is seven times too weak exactly where the standing error has to be removed
  // and the least time to remove it in.
  //
  // Measured on 2026-08-26: the vehicle took a 26 m initial error, drove it
  // through zero and settled at 11 m the other side, where it stayed to
  // touchdown. The kinematics were by then exact - the error changed at
  // precisely the difference between the two sink rates, 34.3 m against an
  // integrated 34.1 - so what was left was simply a loop with no authority to
  // finish the job.
  //
  // wn^3 over three periods: the same statement as before, just evaluated where
  // it is used instead of where it was first written.
  const double w = std::max(wn, 1e-6);
  const double period = 2.0 * kPi / w;
  return w * w / (kVerticalIntegralPeriods * period);
}

double TaemTerminal::verticalCommand(double error, double rateError) const {
  return verticalCommand(error, rateError, verticalFrequency_, sizingAltitudeError_);
}

double TaemTerminal::verticalCommand(double error, double rateError, double wn,
                                     double sizingError) const {
  // Second order: hddot_c = wn^2 e + 2 zeta wn edot. The gains are not
  // independent knobs; they follow from the frequency and damping chosen in
  // configure().
  // Saturate the error at the one the frequency was sized against. configure()
  // picks wn so that sizingAltitudeError_ consumes exactly the load factor
  // allowance, so beyond that error the controller is asking for an
  // acceleration the vehicle is not allowed to produce. It also keeps the
  // branches of the median selection comparable: an unsaturated energy error of
  // tens of kilometres returns hundreds of m/s^2 and wins the selection on
  // magnitude alone rather than on being the binding constraint.
  const double bounded = std::clamp(error, -sizingError, sizingError);
  return wn * wn * bounded + 2.0 * verticalDamping_ * wn * rateError;
}

double TaemTerminal::aoaForVerticalAccel(const VehicleState &state, double verticalAccel,
                                         double bank) const {
  // Section 3.10 relates commanded vertical acceleration to lift:
  //   hddot = L (cos(bank) cos(gamma) - sin(gamma)/(L/D)) / M - g
  // Solve for the lift, then for the coefficient, then for the attitude. No
  // gain appears anywhere in this: it is the force balance.
  const double area = vehicle_.referenceArea;
  if (area <= 0.0 || state.mass <= 0.0) return geometry_.bestGlideAoa;

  const double g = nav::gravity(planet_, state.radius);

  // Aerodynamics: airspeed. The vehicle's coefficients know nothing about the
  // ground.
  const double mach = state.mach;

  const double ld = std::max(vehicle_.aero.liftToDrag(mach, geometry_.bestGlideAoa), 0.5);
  const double shape =
      std::cos(bank) * std::cos(state.fpa) - std::sin(state.fpa) / ld;
  if (std::fabs(shape) < 0.1) return geometry_.bestGlideAoa;

  double lift = state.mass * (verticalAccel + g) / shape;

  // Lift floor, from the profile's minimum load factor.
  //
  // This used to be a flat zero - negative lift was never a terminal command -
  // and that was right while nothing bounded it: with maxLoadFactor unset an
  // unbounded negative lift drops aoaForLift onto the bottom of the table,
  // which for this vehicle is minus ten degrees. The floor is what makes it
  // safe, not the sign.
  //
  // Opened to n = -1 on 2026-08-28 at the project owner's decision, so that
  // there is something to concede when the vehicle is high on energy at the
  // flare and everything else is spent. With min_load_factor at zero the
  // behaviour is exactly what it was.
  //
  // Two things a reader should know before using it. It is a CONCESSION and the
  // planned trajectory must never require it; and the attitude it asks for is
  // outside the measured envelope - n = -1 at 15 kPa needs about minus eight
  // degrees of angle of attack, and this project's pitch authority curve is
  // measured from plus two and a half upwards. Nothing is known about holding
  // the vehicle there.
  const double g0Lift = planet_.meanRadius > 0.0
                            ? planet_.mu / (planet_.meanRadius * planet_.meanRadius)
                            : 9.81;
  lift = std::max(lift, vehicle_.minLoadFactor * state.mass * g0Lift);

  // Never ask for more than the design load factor, whatever the geometry says.
  // Applied last so it wins over everything else, which is the priority
  // section 3.1 gives it: the outermost bound exists to stop the wings being
  // pulled off chasing an optimum.
  const double g0 = planet_.meanRadius > 0.0
                        ? planet_.mu / (planet_.meanRadius * planet_.meanRadius)
                        : 9.81;
  const double dynamicPressure = std::max(state.dynPressure, 1.0);

  // Bound the TOTAL aerodynamic load, not the lift alone.
  //
  // This clamped the lift at n m g, which is not the quantity the limit is
  // stated on. The load factor a vehicle is rated to is the whole aerodynamic
  // force over its weight, and drag is part of it - a large part at the
  // attitudes a pull-out reaches. Measured 2026-08-29: with the lift clamped at
  // three g the grid's worst case flew 3.96 g, and the two numbers are not in
  // conflict because they are different quantities.
  //
  // That mattered for more than tidiness. It made the load factor useless as a
  // gate: raising the vertical bandwidth so the loop takes the stick back
  // earlier - which flies the trajectory far better, the interface range miss
  // falling from 159.0 km to 66.3 - broke a limit the clamp was supposed to
  // hold, so the improvement could not be kept. With the bound honest, the loop
  // saturates against the real limit instead of stepping over it, and the
  // earlier pull becomes affordable to try.
  //
  // Solved by walking the attitude down rather than by inverting the polar. The
  // drag coefficient is a table and its inverse is not single valued; the
  // required lift is monotone in the attitude below the stall, so backing off
  // one step at a time from the attitude the lift alone asks for converges on
  // the largest attitude that fits, and it does so in a handful of steps at the
  // errors that reach here.
  if (vehicle_.maxLoadFactor > 0.0 && state.mass > 0.0) {
    const double limit = vehicle_.maxLoadFactor * state.mass * g0;
    lift = std::min(lift, limit);

    double aoa = vehicle_.aero.aoaForLift(mach, lift / (dynamicPressure * area));
    for (int i = 0; i < 24; ++i) {
      const double cl = vehicle_.aero.lift(mach, aoa);
      const double cd = vehicle_.aero.drag(mach, aoa);
      const double total = dynamicPressure * area * std::sqrt(cl * cl + cd * cd);
      if (total <= limit) break;
      aoa *= 0.9;
    }
    return aoa;
  }

  const double cl = lift / (dynamicPressure * area);
  return vehicle_.aero.aoaForLift(mach, cl);
}

double TaemTerminal::boundToLoadFactor(const VehicleState &state, double aoa) const {
  // The largest attitude whose TOTAL aerodynamic load fits the design limit.
  //
  // Total, not lift: the load factor a vehicle is rated to is the whole
  // aerodynamic force over its weight, and drag is part of it. Walked down
  // rather than inverted, because the drag coefficient is a table whose inverse
  // is not single valued while the load is monotone in the attitude below the
  // stall.
  if (vehicle_.maxLoadFactor <= 0.0 || state.mass <= 0.0 || vehicle_.referenceArea <= 0.0) {
    return aoa;
  }
  const double g0 = planet_.meanRadius > 0.0
                        ? planet_.mu / (planet_.meanRadius * planet_.meanRadius)
                        : 9.81;
  const double limit = vehicle_.maxLoadFactor * state.mass * g0;
  const double q = std::max(state.dynPressure, 1.0);

  double out = aoa;
  for (int i = 0; i < 24; ++i) {
    const double cl = vehicle_.aero.lift(state.mach, out);
    const double cd = vehicle_.aero.drag(state.mach, out);
    if (q * vehicle_.referenceArea * std::sqrt(cl * cl + cd * cd) <= limit) break;
    out *= 0.9;
  }
  return out;
}

double TaemTerminal::stallDynPressure(const VehicleState &state, double bank) const {
  // The inequality this whole protection is built on:
  //
  //   q S CLpeak  >=  n m g,   n = 1 / cos(bank)
  //
  // solved for q, with a margin on the speed so the answer is a floor to stay
  // away from rather than the edge itself.
  //
  // CLpeak is this vehicle's, read from its own table. It is not a landing
  // condition and must never be used as one: DeltaGlider lands at 150 m/s and
  // nearly flat, about three times the speed this returns at one g at sea
  // level. Deriving a touchdown speed from the lift peak was tried once and was
  // wrong; deriving the edge of flight from it is what it is for.
  const double clPeak = vehicle_.aero.maxLift(state.mach);
  if (clPeak <= 0.0 || vehicle_.referenceArea <= 0.0 || state.mass <= 0.0) return 0.0;

  const double g0 = planet_.meanRadius > 0.0
                        ? planet_.mu / (planet_.meanRadius * planet_.meanRadius)
                        : 9.81;

  // Load factor the bank alone demands, capped at the design limit. The cap is
  // not a fudge: the guidance is never allowed to ask for more than that, so
  // the floor need not assume more either, and without it a vehicle whose bank
  // limit is 90 degrees gets an infinite floor.
  const double cosBank = std::max(std::cos(std::fabs(bank)), 1e-3);
  const double loadFactor = std::min(1.0 / cosBank, std::max(vehicle_.maxLoadFactor, 1.0));

  // Flight path angle is deliberately absent. A cos(gamma) term would relax the
  // floor exactly while the vehicle is pitching up out of control, which is the
  // one moment it must not relax. The floor states what holding this bank
  // costs, not what this instant's trajectory happens to need.
  const double weightPerArea = state.mass * g0 / vehicle_.referenceArea;
  const double stall = kStallSpeedMargin * kStallSpeedMargin * loadFactor * weightPerArea / clPeak;

  // And a stated floor underneath the computed one.
  //
  // The computed floor is what the wing needs at this instant and it is
  // correct, but it is also generous where the vehicle is light or shallow, and
  // the plan should not be allowed to route through those places just because
  // the arithmetic permits it. Measured on the Habana deorbit of 2026-08-28:
  // the vehicle entered the terminal phase at 3611 Pa against a computed floor
  // of 3611 - a margin of exactly nothing - and the S-turn then asked it for
  // forty-nine degrees of bank, which raises this floor as 1/cos. The stated
  // floor is that measurement, rounded, so the planner cannot put the interface
  // there again.
  //
  // The higher of the two always wins, so stating it can only tighten.
  return std::max(stall, vehicle_.minDynPressure);
}

HacGeometry TaemTerminal::hacGeometry() const {
  HacGeometry hac;
  hac.radius = geometry_.hacRadius;
  hac.radiusGain = geometry_.hacRadiusGain;
  hac.finalDistance = geometry_.finalDistance;
  hac.outerGlideSlope = geometry_.outerGlideSlope;
  hac.innerGlideSlope = geometry_.innerGlideSlope;
  hac.approachSpeed = geometry_.approachSpeed;
  hac.steepAim = geometry_.steepAim;
  hac.touchdownAim = geometry_.touchdownAim;
  hac.referenceDynPressure = geometry_.referenceDynPressure;
  hac.flareEntry = geometry_.flareEntry;
  hac.flareStart = geometry_.flareStart;
  hac.flareEnd = geometry_.flareEnd;
  return hac;
}

bool TaemTerminal::approachCommitted() const {
  // The turn is the commitment. Up to it the vehicle is only tracking a
  // heading and can be sent to a different circle or a different threshold for
  // nothing; from it onwards the circle it is turning around is the only one it
  // can fly.
  return leg_ != Leg::Acquire && leg_ != Leg::STurn;
}

void TaemTerminal::setApproachSide(int side) {
  if (side == 0) return;
  sideChosen_ = true;
  if (approachCommitted()) return;
  hacSide_ = side > 0 ? 1 : -1;
}

double TaemTerminal::manoeuvreBank(double currentBank) const {
  // The bank the airspeed floor has to leave room for, which is not the bank
  // being flown at this instant.
  //
  // Sized on the bank actually held, the floor and the bank limit deadlock. The
  // floor is the dynamic pressure that carries one over cosine of the bank. The
  // bank limit, two hundred lines below, is the arc cosine of weight over the
  // lift that dynamic pressure buys. Fly wings level and the floor is the one g
  // floor; sit on it and the lift available equals the weight exactly, so the
  // limit closes to zero and the vehicle may never bank again. It cannot begin
  // a turn because it is not already in one.
  //
  // That deadlock is not hypothetical. The run of 2026-08-25 held Q MIN from
  // twenty three kilometres all the way to the ground while the acquisition leg
  // asked for forty degrees of bank and was granted nought point one, flew
  // straight over the threshold six thousand metres high and fell beyond it.
  //
  // So the floor reserves the bank the approach is designed around rather than
  // the bank of the moment. The alignment circle was sized at turnBankNominal,
  // so that is the reserve for as long as any alignment remains to be flown. On
  // final the lateral loop only trims a small offset and asks for nothing.
  const double reserve = (leg_ == Leg::Acquire || leg_ == Leg::STurn || leg_ == Leg::HacTurn)
                             ? geometry_.turnBankNominal
                             : 0.0;
  return std::max(std::fabs(currentBank), reserve);
}

Command TaemTerminal::update(const VehicleState &state, const nav::NavSolution &navSolution,
                             const Target &target, double dt) {
  (void)navSolution;

  Command command;
  command.valid = true;

  const RunwayFrame frame = runwayFrame(state, target);
  const double heightAboveRunway = state.altitude - target.elevation;

  // Ground speed for the geometry: turn radius, lateral rate, range and energy
  // are all statements about motion over the ground.
  const double speed = std::max(state.groundSpeed, kMinSpeed);
  const double g0 = planet_.meanRadius > 0.0
                        ? planet_.mu / (planet_.meanRadius * planet_.meanRadius)
                        : 9.81;

  double turnAngle = 0.0;
  double turnRadius = geometry_.hacRadius;
  const double predicted = predictedRange(frame, state, turnAngle, turnRadius);

  const double centreX = -geometry_.finalDistance;
  const double centreY = hacSide_ * rolloutRadius();
  const double toCentreX = centreX - frame.x;
  const double toCentreY = centreY - frame.y;
  const double distanceToCentre = std::sqrt(toCentreX * toCentreX + toCentreY * toCentreY);

  // --- energy state ---------------------------------------------------------
  const double energy = heightAboveRunway + speed * speed / (2.0 * g0);
  const double energyRef = referenceEnergy(predicted);

  // Bounds: how much the approach can still spend, and how much it can still
  // stretch. Spending is the extra drag of the speedbrake over the run home;
  // stretching is the range gained by flying clean instead of braked.
  const double brakeCd = vehicle_.referenceArea > 0.0
                             ? vehicle_.speedbrakeDragArea / vehicle_.referenceArea
                             : 0.0;
  const double sound = planet_.speedOfSoundSL > 0.0 ? planet_.speedOfSoundSL : 340.0;
  const double cdClean =
      vehicle_.aero.drag(speed / sound, geometry_.bestGlideAoa);
  // Height lost per metre of ground track is Cd/Cl, so the two edges of the
  // corridor are just the drag polar read at two attitudes.
  //
  // The old expression counted the SPEEDBRAKE ALONE as the means of spending
  // energy - brakeCd/(cdClean + brakeCd) - and then applied that fraction to the
  // whole remaining range at the outer slope. Two things were wrong with it and
  // both were large.
  //
  // It ignored the attitude, which is by far the bigger lever: this vehicle's Cd
  // runs from 0.0676 at its best glide attitude to 0.3893 at the lift peak, a
  // difference of 0.32, against a speedbrake worth 0.0444. Seven times.
  //
  // And it was symmetric, which the physics is not. Flying clean at best glide
  // this vehicle glides at 13.2 degrees, and at the lift peak with the brake out
  // at 23.5, against a reference slope of 20. So it can stretch far more than it
  // can spend, and the old band advertised the same 17.9 km in both directions.
  //
  // Measured on 2026-08-25: the vehicle took handover with 12.5 km of surplus
  // against an advertised band of 19.9 km, was therefore judged to be inside
  // its corridor, never entered an S-turn, and floated over the runway. Against
  // the real spending edge of about 8.7 km it was outside the corridor from the
  // first second and should have been turning.
  const double mach = speed / sound;
  const double refSlope = std::tan(geometry_.outerGlideSlope);

  const double clPeak = vehicle_.aero.maxLift(mach);
  const double aoaPeak = clPeak > 0.0 ? vehicle_.aero.aoaForLift(mach, clPeak) : vehicle_.taemAoa;
  const double cdPeak = vehicle_.aero.drag(mach, aoaPeak) + brakeCd;
  const double spendSlope = clPeak > 0.0 ? cdPeak / clPeak : refSlope;

  const double clBest = vehicle_.aero.lift(mach, geometry_.bestGlideAoa);
  const double stretchSlope = clBest > 0.0 ? cdClean / clBest : refSlope;

  const double spendBand = std::max(spendSlope - refSlope, 0.0) * predicted;
  const double stretchBand = std::max(refSlope - stretchSlope, 0.0) * predicted;

  // The speedbrake works on a surplus, so its normalising scale is the spending
  // edge and not some average of the two.
  const double energyBand = std::max(spendBand, 1.0);

  terminal_.predictedRange = predicted;
  terminal_.referenceEnergy = energyRef;
  terminal_.energyError = energy - energyRef;
  terminal_.maxEnergy = energyRef + spendBand;
  terminal_.minEnergy = energyRef - stretchBand;
  // What it will cost to come back, charged against the surplus before the
  // S-turn is allowed to end.
  //
  // The manoeuvre is entered on a surplus and left when the surplus is gone,
  // and that is one turn too few. The vehicle leaves it pointing away from the
  // alignment path and has to turn back, and the turn back is flown at the same
  // bank as the turn out. Nothing was charging for it.
  //
  // Measured on 2026-08-25: the S-turn shed 21160 m of energy height to close
  // 7155 m of surplus, and did so honestly - the reference fell 14005 m
  // underneath it as the range closed. It exited at +5497 m, correctly. Then
  // the vehicle held forty-six degrees of bank for another FORTY SECONDS while
  // the lateral channel turned it back onto the acquisition course, and the
  // error went +4915 to -3495. The manoeuvre closed seven kilometres of surplus
  // and the return opened eight and a half of deficit.
  //
  // The cost is not a guess. In a banked glide the vertical lift is L cos phi,
  // so at a fixed attitude the path steepens to
  //
  //     tan(gamma) = (Cd / Cl) / cos(phi)
  //
  // and the ground track flown while turning out a heading error is
  // psi V^2 / (g tan phi). The excess over the reference slope, times that
  // distance, is what the return will spend. Every term is measured or already
  // in the profile.
  //
  // Charged from the heading, not from the name of the leg.
  //
  // It used to be computed only while leg_ was STurn, and the leg was then
  // chosen from a threshold containing it. That is an algebraic loop, and worse
  // than an ordinary one: the threshold moved AGAINST the state it selected. In
  // the S-turn the cost was positive, so the bar was high and leaving was easy;
  // out of it the cost was zero, so the bar was low and entering was easy. At
  // the boundary the leg therefore alternated every guidance cycle, and the
  // lateral channel was handed a full amplitude bank reversal, plus to minus
  // forty-five degrees, at ten hertz for tens of seconds. The vehicle cannot
  // follow that - the roll rate limit is five degrees a second - so what it
  // actually flew was the average, which is a manoeuvre nobody designed.
  //
  // The way home has to be paid for whenever the vehicle is pointing away from
  // the course it will have to be on, which is a fact about its heading and not
  // about which branch is running. Computed that way it is a continuous
  // function of a physical state: the heading cannot jump, so neither can the
  // threshold, and the loop is gone without a hysteresis band having to be
  // invented to hide it.
  //
  // The bank is the one the return would be flown at, which the paragraph above
  // already says is the bank of the turn out - a known constant - rather than
  // whatever the vehicle happens to be holding this instant. Using the
  // instantaneous bank would put a near zero tangent in a denominator every time
  // the wings came level.
  double returnCost = 0.0;
  double returnDrift = 0.0;
  {
    const double phi = kBankLimitSTurn * vehicle_.maxBankAngle;
    const double tanPhi = std::tan(phi);
    const double cosPhi = std::cos(phi);
    const double headingBack = std::fabs(nav::wrapPi(state.heading - desiredHeadingLast_));
    if (tanPhi > 1e-3 && cosPhi > 1e-3 && headingBack > 0.0) {
      const double cl = vehicle_.aero.lift(mach, lastAoa_);
      const double cd = vehicle_.aero.drag(mach, lastAoa_) + brakeCd * lastBrake_;
      if (cl > 1e-6) {
        const double slopeInTurn = (cd / cl) / cosPhi;
        const double track = headingBack * speed * speed / (g0 * tanPhi);
        returnCost = std::max(slopeInTurn - refSlope, 0.0) * track;
      }

      // And how far SIDEWAYS the same return travels, which is the other half
      // of its price and was not being charged at all.
      //
      // Same manoeuvre, same bank, same heading to take out. In a coordinated
      // turn the heading closes at g tan(phi) / V while the vehicle slides
      // across at V sin(psi), so
      //
      //     dy/dpsi = V^2 sin(psi) / (g tan(phi))
      //
      // and integrating from the present heading error down to zero gives
      //
      //     drift = V^2 (1 - cos psi) / (g tan(phi)).
      //
      // Nothing in it is a gain. It is the geometry of a turn at a bank the
      // manoeuvre has already chosen.
      returnDrift = speed * speed * (1.0 - std::cos(headingBack)) / (g0 * tanPhi);
    }
  }
  terminal_.returnCost = returnCost;
  terminal_.returnDrift = returnDrift;

  // So the manoeuvre ends while there is still exactly enough surplus left to
  // pay for the way home.
  terminal_.energyHigh = energy > terminal_.maxEnergy + returnCost;
  terminal_.energyLow = energy < terminal_.minEnergy;
  terminal_.turnAngle = turnAngle;
  terminal_.turnRadius = turnRadius;
  terminal_.lateralError = frame.y;

  // --- leg sequencing -------------------------------------------------------
  if (leg_ == Leg::Acquire || leg_ == Leg::STurn) {
    // S-turn only for an energy excess the spiral cannot absorb, section 3.12,
    // and only while it stays on the alignment cone's own side of the runway.
    //
    // The S-turn banks AWAY from the cone by construction, and left to run
    // until the energy came down it did exactly that: on 2026-08-25 it held the
    // bank limit for fifty seconds and carried the vehicle from six kilometres
    // right of the centreline to fourteen kilometres left of it, across the
    // extended centreline and to the far side of the cone the approach
    // selection had just chosen.
    //
    // The selection was right when it was made. It picks the cone on the side
    // the vehicle is already on, precisely to avoid crossing, and the crossover
    // penalty is what decided it. Half a minute later the S-turn had made that
    // choice wrong, and the choice cannot be revisited: it is a commitment.
    //
    // So the excursion stops at the centreline. Whatever surplus is left goes
    // to the spiral trim and the speedbrake, which are the two things sized for
    // it, rather than to a manoeuvre that undoes the approach.
    //
    // Stopped where the vehicle will END UP, not where it is. Testing the
    // present position stops the COMMAND at the centreline and the vehicle goes
    // on across it, because at that instant the whole heading error of the
    // manoeuvre is still to be taken out and every second of taking it out is
    // flown sideways.
    //
    // Habana, 2026-08-28, and it cost the landing. The approach selection had
    // chosen the near cone, correctly and for exactly this reason: the vehicle
    // was 6.4 km out on that same side, converging at 14 degrees, and the cone
    // centre lay 354 m from its own track. Cost 6.008, the cheapest of the four
    // by a wide margin. Then the S-turn ran until y changed sign at t=4553.9
    // and handed the lateral channel a vehicle at 722 m/s with 28.9 degrees of
    // heading error pointing away. It carried another 7155 m across before the
    // rate was gone, ending 7.3 km on the WRONG side of a cone it could not
    // re-choose. The pilot took over.
    //
    // The return was already being paid for in energy twenty lines above and
    // not in geometry, which is half a manoeuvre costed. The same drift term
    // closes it. Replayed against that recording the guard ends the S-turn at
    // t=4544.4, ten seconds earlier, at y = -2692 with 19.6 degrees to take
    // out and 2734 m of drift left to run: it arrives within about forty metres
    // of the centreline instead of 7.3 km beyond it.
    //
    // The drift term under-reads the measured excursion by a fifth - 5.6 km
    // predicted against 7.2 km flown - because the reversal itself, plus 49.5
    // degrees through zero to minus 48.7, is flown at the old bank before the
    // new one takes effect. It is not modelled, and the error it leaves is in
    // the safe direction: leaving the S-turn early spends less energy than
    // planned, and the speedbrake and the spiral trim are sized for exactly
    // that surplus. Leaving late crosses the centreline, and nothing is sized
    // for that.
    const bool crossedOver = frame.y * hacSide_ <= returnDrift;

    // And never while the vehicle is below its own reference altitude.
    //
    // The S-turn exists to spend energy the approach cannot absorb. Below the
    // path there is no such energy, whatever the energy balance says, because
    // the balance counts height and speed together and the vehicle in that
    // state has the total but not the split: plenty of speed and no height.
    // Spending it makes the split worse, and the split is the thing that has to
    // be right to land.
    //
    // Measured on the short scenario of 2026-08-25: the vehicle entered the
    // terminal phase 6833 m ABOVE the reference with 13329 m of surplus, held
    // the S-turn and full speedbrake for eighty seconds, and passed through the
    // reference at t=77 without either of them noticing. By t=97 it was 2010 m
    // BELOW the path with 237 m of surplus still on the books and the brake
    // still fully out. It never recovered and touched down 551 m short.
    const bool belowReference = heightAboveRunway < terminal_.referenceAltitude;

    // The S-turn is WITHDRAWN, by the project owner's decision of 2026-08-30.
    // The code below it stays; only the selection is switched off.
    //
    // The reason is not that the manoeuvre is wrong. It is that until now the
    // terminal phase was being handed states from anywhere between 800 and 3000
    // km out, and the S-turn was the only instrument big enough to absorb the
    // resulting surplus - so it was asked to do the work the entry should have
    // done, and it was asked to do it on the basis of an energy comparison that
    // was itself wrong. Twice it spent more energy than there was: on
    // 2026-08-29 it was engaged correctly by its own rule and the vehicle still
    // went into the sea.
    //
    // With the entry now required to arrive inside the capture zone, the
    // surplus the terminal phase sees should be inside what the speedbrake and
    // the spiral trim can absorb - MEASURED at 5670 m and 2117 m of radius
    // travel respectively. If it is not, that is an entry failure and must be
    // recorded as one rather than hidden by a manoeuvre that turns a delivery
    // problem into a landing problem.
    //
    // It comes back when there is a measured case the cheap instruments cannot
    // absorb AND the entry delivered inside the zone. Not before.
    constexpr bool kSTurnEnabled = false;
    leg_ = (kSTurnEnabled && terminal_.energyHigh && !crossedOver && !belowReference)
               ? Leg::STurn
               : Leg::Acquire;
    // Into the turn on GEOMETRY alone. The energy gate that used to sit here
    // (!energyHigh) was backwards, as the project owner put it: the arc IS the
    // energy absorber, and refusing it exactly when there is energy to absorb
    // takes the instrument away at the moment it is needed. Surplus on the arc
    // is what the spiral trim and the speedbrake are for.
    //
    // turnAngle > 0 keeps out the one case that must not enter: a vehicle that
    // has already slipped past the rollout radial, whose remaining sweep
    // wrapped to nearly a full circle and was killed to zero. Entering the turn
    // there produced an instant exit to PREFINAL - the Habana takeover - and
    // with the acquisition aim fixed to join the arc before the rollout point,
    // a zero here means the approach must be flown again, not abandoned.
    // And on SPEED. The circle is only a path if the vehicle can hold it: the
    // bank that holds radius r at speed v is atan(v^2 / (g r)), and past the
    // turn bank limit the circle is not flyable at any command.
    //
    // Measured before this gate existed, on the owner's rendered Habana flight
    // of 2026-08-31. The turn was entered at 328 m/s, where the circle needs 61
    // degrees against a limit of 40; at 40 degrees and that speed the vehicle
    // turns on a 13 km radius, twice the circle, so it was carried past the
    // exit in a wide loop, handed to the final straight with a hundred degrees
    // of heading error, and drew two full circles across the approach axis
    // before meeting the ground 17 km short. The seven flights that landed on
    // the strip all entered between 214 and 226 m/s - at the limit, because
    // the acquire leg with the brake out sheds energy down to exactly what the
    // circle can take. This gate does not slow anything; it refuses to start a
    // manoeuvre that cannot be flown, and the acquire leg keeps aiming and
    // keeps braking until it can.
    const double holdableSpeed =
        std::sqrt(g0 * turnRadius * std::tan(std::max(geometry_.turnBankLimit, 0.05)));
    if (distanceToCentre < kTurnEntryMargin * turnRadius && turnAngle > 0.0 &&
        speed <= kTurnEntrySpeedMargin * holdableSpeed) {
      leg_ = Leg::HacTurn;
    }
  }
  if (leg_ == Leg::HacTurn) {
    // Leave the turn when the sweep still to fly is the sweep that will be
    // consumed rolling wings level, so the roll finishes at the tangency point
    // rather than starting there.
    //
    // The lead is derived, not chosen. Rolling out takes bank over roll rate,
    // both from the profile; the turn rate at that bank and this speed is
    // g tan(bank) / V; and the bank averages half its value through the roll.
    // For DeltaGlider that is 5.7 s and 4.4 degrees of sweep.
    //
    // What this replaces was a heading band of 8.6 degrees, which is not a
    // geometric condition at all. Both of its companion tests were satisfied
    // for the whole end of the turn, so in practice the vehicle stopped turning
    // the moment its heading entered the band, wherever it happened to be:
    // measured, it left 1239 m before the tangency point with 200 to 300 m of
    // offset still on, and the pre-final loop is far too slow to take that out
    // in the time left. TM-104744 transitions on a distance, DR3, for the same
    // reason.
    const double turnRate =
        g0 * std::tan(std::max(geometry_.turnBankNominal, 1e-3)) / std::max(speed, kMinSpeed);
    const double rollTime = vehicle_.maxBankRate > 0.0
                                ? geometry_.turnBankNominal / vehicle_.maxBankRate
                                : 0.0;
    const double rollOutSweep = 0.5 * turnRate * rollTime;
    if (turnAngle <= rollOutSweep) {
      // Only ALIGNED. The sweep test says the geometry is used up; it does not
      // say the vehicle is pointing down the runway, and on the flight above
      // the two disagreed by a hundred degrees - the vehicle had been carried
      // wide, its radial angle wandered until the sweep read small, and the
      // final straight was handed a vehicle pointing away from the airfield.
      // The straight's own loop is sized to remove hundreds of metres and a
      // few degrees in the distance available, not a reversal, so handing it
      // one converts a bad turn into a crash landing. A vehicle that leaves
      // the turn misaligned goes back to ACQUIRE and flies the approach again:
      // the same rule the reset uses, for the same reason.
      if (std::fabs(frame.headingError) <= kTurnExitHeadingGate) {
        leg_ = Leg::Prefinal;
        phase_ = Phase::Approach;
      } else {
        leg_ = Leg::Acquire;
      }
    }
  }
  // The flare begins when the vehicle is a flare height above the SHALLOW
  // SEGMENT, not above the runway.
  //
  // Those are two different heights and the difference is not small. The flare
  // altitude is derived as the height the pull-up arc loses between the two
  // slopes, which is a height above the shallow segment; the shallow segment is
  // itself a hundred metres up where the arc starts. Comparing the arc's height
  // against height above the runway therefore started the flare a hundred
  // metres too low, which is half of what it needs, and the vehicle arrived at
  // the ground with most of its sink rate intact.
  if (leg_ == Leg::Prefinal) {
    // The flare begins where the ARC begins, which is a range and not a height
    // above the shallow segment.
    //
    // This tested the height against flareAltitude, which used to be the height
    // of the whole transition and is now the top of the shallow segment: 28 m
    // instead of 101. The arc, meanwhile, starts 292 m up. So the leg boundary
    // and the manoeuvre it names came apart, and the arc was flown in the
    // pre-final leg at the pre-final loop bandwidth, which is a twenty-three
    // second period against an arc that lasts eight.
    //
    // Measured on the approach of 2026-08-25: the reference curved as it should,
    // 353 m to 174 to 108 to 48, and the vehicle went straight through it at
    // sixty-two metres per second from a thousand metres down to fifty with its
    // wing unloaded, then hit the ground eleven hundred metres short. The flare
    // leg finally engaged at fifty-two metres, with nothing left to do.
    //
    // Stated against the range, the boundary is the arc's own start and cannot
    // drift away from it again.
    if (predicted <= geometry_.flareStart) leg_ = Leg::Flare;
  }
  if (state.onGround || heightAboveRunway <= 0.5) {
    if (leg_ != Leg::Rollout && leg_ != Leg::Stopped) {
      leg_ = Leg::Rollout;
      phase_ = Phase::Rollout;
    }
    // The vehicle's own speed, not the floored one.
    //
    // This tested `speed`, which is state.groundSpeed floored at kMinSpeed - and
    // kMinSpeed is 1.0, the same number the test compares against. So the
    // condition was speed < 1.0 on a quantity that can never be below 1.0, and
    // the STOPPED leg was unreachable. Confirmed across every recording this
    // project has: three flights that rolled to a complete halt, none of them
    // showing a single STOPPED sample, and Phase::Complete never once set.
    //
    // The floor exists because a dozen expressions above divide by speed. It has
    // no business in a test about whether the vehicle has come to rest.
    //
    // It matters beyond tidiness: an unattended run has no other way to know the
    // flight is over, so the batch script waited out its timeout on every
    // successful landing.
    if (state.groundSpeed < kStoppedSpeed) {
      leg_ = Leg::Stopped;
      stopped_ = true;
      phase_ = Phase::Complete;
    }
  }

  // --- spiral resizing ------------------------------------------------------
  // The third energy control, after the vertical loop and the speedbrake:
  // change how much is left to fly. Runs after the leg sequencing so it sees
  // the leg this cycle is in, and takes effect on the next one.
  // Deadband as a height: a tenth of the flare arc, which is the smallest
  // vertical feature the approach has. Getting the rollout inside that is the
  // turn having done its job.
  // Deadband as a height: a tenth of the flare entry height, which is the
  // vertical scale the approach is built on. Rolling out inside that is the
  // turn having done its job.
  updateRadiusTrim(frame, state, terminal_.altitudeError,
                   kRadiusTrimDeadband * std::max(geometry_.flareEntry, 1.0), turnAngle, dt);
  terminal_.turnRadiusTrim = radiusTrim_;

  // --- vertical channel -----------------------------------------------------
  // On final the reference is a function of the SIGNED along track position,
  // not of the unsigned range.
  //
  // predicted is a distance and cannot be negative, so the moment the vehicle
  // crosses the threshold it starts growing again and every reference built on
  // it turns around and climbs. That single fact produced every symptom chased
  // this session: the vehicle lifting off its own flare, the glide slope floor
  // firing over the runway, the shallow line asking for twenty-five metres at a
  // point where it should be asking for ten. Measured on 2026-08-25 at 273 m
  // past the threshold, the reference wanted 24.7 m and rising while the
  // vehicle sat at 20.3 m and level.
  //
  // frame.x is signed: negative short of the threshold, positive past it. Minus
  // frame.x is therefore the range to the threshold with its sign kept, and the
  // reference falls through zero at the aim point as it should.
  const bool onFinalApproach = leg_ == Leg::Prefinal || leg_ == Leg::Flare;
  //
  // The remaining PATH, not the name of the leg.
  //
  // This picked -frame.x as soon as the leg said Prefinal and predicted before
  // that, and the two do not meet at that boundary. The leg turns Prefinal when
  // the sweep left is small enough to roll the wings level through, which is a
  // LATERAL statement; the vehicle still has the rest of that sweep and its
  // tangent to fly. Measured 2026-08-27 at the boundary: predicted jumped 16631
  // to 14738, a step of 1893 m, while -frame.x went 14745 to 14729 without a
  // ripple. The reference height fell 563 m in one cycle and handed the straight
  // an error the alignment turn had just finished removing - the turn delivered
  // the vehicle 3 m off its reference and the next sample said 563.
  //
  // predicted is the path: run-in plus arc plus the straight while the turn is
  // still to be flown, and the distance to the threshold once it is not. Past
  // the threshold it is useless, because it is unsigned and starts growing
  // again, which is what -frame.x was brought in to fix. So take the larger of
  // the two while short of the threshold, and -frame.x beyond it. While the turn
  // remains, predicted is the larger and is right; as the turn is consumed it
  // falls to meet -frame.x and the two merge with no step to cross.
  // Past the threshold means past it AND near the centreline, not past it on
  // one axis while a hundred kilometres away.
  //
  // frame.x is the coordinate ALONG the runway axis. Testing it alone answers
  // "is the vehicle's projection beyond the threshold", which is not the same
  // question as "has the vehicle passed the runway" and gives the wrong answer
  // for anything abeam. Measured on the 400 km flight of 2026-08-27: at the
  // handover into TAEM the vehicle was 23.9 km beyond the threshold on this axis
  // and 74.5 km to the SIDE of it - not past the runway by any reading - and
  // this test said it was. The reference range went negative, the glide slope
  // floored at zero, and the channel published a reference altitude of 479 m for
  // a vehicle at 42.8 km and a hundred kilometres out.
  //
  // That number was not an arithmetic slip. It is what the energy reference
  // asymptotes to when it is asked about a point behind the runway, and asking
  // it that was the fault. A guidance that answers questions outside its domain
  // with a number instead of a refusal is the failure this file has spent the
  // day removing from other columns.
  //
  // The lateral bound is the alignment circle's own radius: inside it the
  // vehicle is on the approach and along-track position means something; outside
  // it the vehicle is somewhere else entirely and the distance that matters is
  // the distance to the runway, not its shadow on the runway's axis.
  const bool pastThreshold =
      frame.x > 0.0 && std::fabs(frame.y) < rolloutRadius();
  const double referenceRange =
      pastThreshold ? -frame.x : std::max(predicted, std::fabs(frame.x));

  // Capture the glide slope from above, once, and never let go.
  //
  // The glide slope is a LANDING geometry. Extending it back through the whole
  // of the terminal area is what asked the vehicle to be at 44.7 km with 125 km
  // still to run. Until it is captured the channel flies the energy reference,
  // which is the same energy line but split into height and speed by the
  // dynamic pressure the approach is flown at.
  //
  // From above only, and that is not fussiness: the outer slope is steeper than
  // this vehicle glides clean, so it is reached by descending onto it and cannot
  // be reached by climbing to it. A vehicle arriving below it is short, and
  // short is flown at best glide until the slope comes down to meet it.
  // The glide slope is captured when the straight begins, not where the two
  // curves happen to touch.
  //
  // The old rule waited for the vehicle to descend onto the slope, with an
  // unconditional fallback at flareStart for anyone who had not. Both halves
  // were wrong, and for the same underlying reason: the energy reference and
  // the glide slope are not two descriptions of one path. They touch at exactly
  // ONE range and diverge everywhere else, and that range is not a design
  // choice - it is wherever referenceDynPressure was defined, because only at
  // that height does holding that pressure mean flying at the approach speed
  // the energy budget was written with. Computed for this geometry: they cross
  // at 10247 m, at 3002 m of height, which is approachHeight to the metre.
  //
  //   range m     glide slope   energy ref   difference
  //     12098          3675.4       3561.9       -113.5
  //     10247          3002.0       3002.0          0.0
  //      6720          1717.9       1917.4       +199.4
  //      4198           800.0       1129.1       +329.1
  //         0             0.0        433.9       +433.9
  //
  // So the descent test is a razor: it fires only if the vehicle passes 10247 m
  // within a few tens of metres of the slope. Measured on the flight from the
  // ISS, the vehicle was 37 m above it there and missed, after which the energy
  // reference climbs away and the crossing can never happen. The fallback then
  // fired at 4198 m and stepped href down 329 m in one cycle, four kilometres
  // from the threshold. The vertical command saturated at the negative load
  // factor limit, the lift truncated to zero, and the vehicle was handed the
  // zero-lift attitude on short final. It touched down 318 m SHORT at 159 m/s
  // with 7.3 m/s of sink and bounced. That happened twice today.
  //
  // The fallback cannot simply be deleted either. The energy reference never
  // reaches the ground: it asymptotes 434 m above the runway, because the split
  // spends 1218 m of a 1667 m energy budget on velocity head. Something has to
  // force the switch.
  //
  // What was actually wrong is WHERE the energy reference is used. It exists
  // because extending the glide slope back through the whole terminal area asks
  // for 44.7 km with 125 km still to run. That argument is sound out there and
  // has no force on the straight: at the far end of the straight the slope asks
  // for 3675 m, which is an ordinary height for an ordinary approach. The
  // energy reference belongs to the terminal area BEFORE the straight.
  //
  // So the switch happens where the straight starts. The reference moves 113 m
  // and it moves UP, which is the safe direction - the vehicle is then below its
  // reference and is asked to shallow out, not to dive - and the loop has the
  // whole twelve kilometres of the straight to fly it out, instead of 329 m
  // downward with four kilometres left.
  //
  // The range bound is not belt and braces. reset() can put leg_ straight into
  // Prefinal at any range at all, so onFinalApproach alone would capture the
  // slope for a vehicle tens of kilometres out - which is precisely the failure
  // the paragraph above says the energy reference exists to prevent.
  //
  // Measured with the SAME ruler the reference is measured with, and that is not
  // a detail. This tested `predicted`, which is the range the guidance plans
  // around the spiral, while referenceHeight is evaluated at referenceRange,
  // which on final approach is -frame.x, the signed distance along the runway.
  // The two do not agree, and they disagreed by two kilometres the moment the
  // run-in geometry was corrected: the vehicle captured at -frame.x = 14733
  // while the straight is 14098 long, so it entered the straight BEFORE the
  // straight begins and found itself 561 m above a glide slope that does not
  // extend that far out. The vertical loop then spent the whole straight
  // removing an error it had been handed rather than one it had made, and
  // overshot 17 m doing it - 35 samples past the ten metre requirement, in a
  // flight that otherwise touched down 1 m off the centreline.
  //
  // Two ranges for one boundary is the same class of defect as two datums for
  // one height, which cost a day earlier today, and it is fixed the same way: by
  // making one of them go away.
  // And it must actually have been above the slope, which until now the test
  // only claimed in its comment.
  //
  // The member is named for capture FROM ABOVE and the paragraph above explains
  // why that direction is the only reachable one - the outer slope is steeper
  // than this vehicle glides clean, so it is descended onto and cannot be
  // climbed to - but nothing in the code remembered whether the vehicle had ever
  // been above it. A vehicle arriving low therefore captured a slope it was
  // under and was immediately asked to climb back onto it, which is the one
  // thing an unpowered vehicle cannot do and which the whole paragraph exists to
  // prevent.
  //
  // No fallback is needed and none is wanted. The glide slope DESCENDS towards
  // the runway faster than a vehicle at best glide does, so a vehicle that is
  // short does not stay short: the slope comes down to meet it and the latch
  // sets itself. The fallback that used to force the switch regardless is what
  // put a 329 m step into the reference four kilometres from the threshold.
  aboveGlideSlope_ = aboveGlideSlope_ ||
                     heightAboveRunway >= referenceAltitude(referenceRange);

  if (!captured_ && aboveGlideSlope_ && onFinalApproach &&
      referenceRange <= geometry_.finalDistance) {
    captured_ = true;
  }

  // The path itself, before any of the overrides below rewrite href. The
  // overrides are for flying it; this is for not going under it.
  const double pathHeight = captured_ ? referenceAltitude(referenceRange)
                                      : referenceSplitAltitude(referenceRange);
  double href = pathHeight;
  double hdotRef = captured_ ? referenceAltitudeRate(referenceRange, speed, state.fpa)
                             : referenceSplitAltitudeRate(referenceRange);

  // Over the runway, hold a sink rate and nothing else.
  //
  // Past the threshold there is no height left to regulate: the vehicle is a
  // few metres up with concrete underneath it and the only quantity that
  // matters is how hard it arrives. Tracking a height there is worse than
  // useless, because predicted is an unsigned range and starts GROWING again
  // once the threshold is behind, so the reference climbs away and takes the
  // vehicle with it. Flown on 2026-08-25 it did exactly that: the vehicle
  // lifted off its own flare instead of finishing it.
  //
  // One to four metres per second is the band a landing gear is built for, so
  // the middle of it is the target and the position term is removed entirely by
  // making the reference height the height the vehicle already has.
  // Past the AIM POINT, not past the threshold.
  //
  // The shallow line reaches the ground where the VASI stands, 670 m beyond the
  // threshold, and everywhere short of that it is a real reference the vehicle
  // should be flying down. Switching to a sink hold at the threshold instead
  // threw that reference away twenty-two metres too early, and from there the
  // vehicle had no path to follow at all: it held eighteen metres for two and a
  // half kilometres of runway on 2026-08-25 and landed when its speed ran out.
  //
  // And only near the ground. This rule had no height condition at all, which
  // is fine for a vehicle arriving where it should and fatal for one arriving
  // high: on 2026-08-25 the glider crossed the aim point at two thousand metres,
  // the rule fired, and it then held four metres per second of sink from two
  // kilometres up. That is eight minutes of float and twenty-five kilometres of
  // runway overshoot. The height it applies over is the flare, because the flare
  // is the manoeuvre this rule replaces; above it there is still a reference
  // worth flying and the vehicle should be flying it down, hard.
  //
  // The height is where the arc rejoins the shallow line, about twenty three
  // metres for this geometry, and not the flare ENTRY height of eight hundred.
  // Eight hundred metres is not near the ground: on 2026-08-25 the vehicle
  // crossed the threshold at 797 m, the condition was satisfied, the reference
  // became "hold the height you have", and it flew eighteen kilometres down the
  // runway at four metres per second of sink.
  //
  // On HEIGHT alone, not on where the vehicle is along the runway.
  //
  // The position test was the wrong one twice over. It let the rule fire two
  // thousand metres up on a vehicle that crossed the aim point high, and it
  // kept the rule OFF for a vehicle in the last twenty metres that had not
  // reached the aim point yet - which is the case that matters, because that is
  // where the reference path runs out of usable slope and the vehicle needs a
  // sink rate rather than a line.
  //
  // Measured on 2026-08-26: at twenty-seven metres the vehicle was on its path
  // to within ten centimetres, and over the next fifteen metres of descent it
  // rose eleven metres above it, hung there, lost speed from 124 m/s and
  // dropped on at 3.97 m/s. The flare arrested the sink to nothing instead of
  // leaving the one to four metres per second a landing gear is built for.
  //
  // The height is where the reference path crosses the threshold, which is the
  // shallow line at its aim point: (0 + touchdownAim) tan(inner), about
  // eighteen metres for this geometry. Below that the path has nothing left to
  // say - it is within its own last few metres of the ground - and holding a
  // sink rate is the whole of the task.
  // Start pulling at the height where the sink CAN still be arrested, which is
  // kinematics and nothing else.
  //
  //     h = (hdot^2 - hdot_touchdown^2) / (2 a)
  //
  // Two earlier answers to this were both wrong. Taking it from where the
  // reference line crosses the threshold is a geometric number that knows
  // nothing about how fast the vehicle is falling. Taking it from the speed the
  // vehicle can afford to give away assumes there is speed spare, and a vehicle
  // arriving slow has none - it still has to arrest the sink, and it has to
  // begin sooner rather than later.
  //
  // The acceleration is the one the flare arc is designed around: the geometry
  // states its own peak load factor, 1.3 g for this vehicle, so 0.3 g of it is
  // available to bend the path. The recordings agree - the vertical command
  // through the flare sits at 2.5 to 2.8 m/s^2 against the 2.94 that figure
  // implies.
  //
  // At 12.66 m/s of sink that puts the start at about twenty-seven metres, and
  // it moves with the sink rate rather than staying put, which is the point: a
  // vehicle arriving faster starts higher.
  // A fixed height, and below it the path stops mattering.
  //
  // Two cleverer versions were flown and both failed in ways the simple one
  // does not. Deriving the height from the current sink rate makes the
  // threshold depend on the quantity it controls: the rule fires, the reference
  // sink drops, the vehicle slows, the threshold falls below the height the
  // vehicle has, and it switches off again - a relay, and the shallow approach
  // hunted visibly. Latching it so it cannot switch off removes the hunting and
  // replaces it with a hold that never ends: flown, the vehicle carried 1.5 m/s
  // of sink the whole length of the runway at thirty to sixty metres, raised
  // the nose to sixteen degrees, decayed from 140 m/s to 42 and landed on the
  // far end.
  //
  // The plain geometric height has neither failure. It is not the last word -
  // the flare should begin where the sink can still be arrested, and that
  // depends on the sink and on how long the vehicle takes to rotate - but a
  // threshold that works beats two that oscillate.
  // Set inside the sink hold, and read by the feed-forward far below. The hold
  // flies a different reference from the glide slope, so it needs a different
  // feed-forward, and the one computed down there is for the slope.
  bool inSinkHold = false;
  double sinkHoldAccel = 0.0;

  const double sinkHoldHeight = kSinkHoldHeight;
  if (onFinalApproach && heightAboveRunway <= sinkHoldHeight) {
    href = heightAboveRunway;

    // From whatever the vehicle was doing at the top of the hold, down to one
    // metre per second at the ground, in proportion to the height left.
    //
    // Latched once at entry rather than recomputed, and this matters: a
    // reference derived from the CURRENT sink is a threshold that depends on
    // what it controls, and that has already produced one relay oscillation in
    // this file. Latched, it is simply a line drawn between two points - where
    // the vehicle is and where it has to be - and it cannot chatter.
    //
    // Starting from the sink the vehicle already has also removes the step. The
    // previous version jumped from 5.87 m/s to 1.5 the instant the hold began
    // and let the loop absorb the difference; this begins where the vehicle is
    // and asks for nothing it is not already doing.
    if (!sinkHoldStarted_) {
      sinkHoldStarted_ = true;
      sinkHoldEntry_ = std::max(-speed * std::sin(state.fpa), kTouchdownSink);
      sinkHoldTop_ = std::max(heightAboveRunway, 1.0);

      // And the height integral goes with it, because from here there is no
      // height error for it to be the memory of. href becomes the vehicle's own
      // height on the next line, so the integrator's input is identically zero
      // for the rest of the descent and whatever it happens to be carrying
      // becomes a constant vertical acceleration bias that nothing can remove -
      // sitting on top of the ramp's own feed-forward, over the last thirty
      // metres, where the touchdown point is decided.
      verticalIntegral_ = 0.0;
    }
    const double f = std::clamp(heightAboveRunway / sinkHoldTop_, 0.0, 1.0);
    hdotRef = -(kTouchdownSink + f * (sinkHoldEntry_ - kTouchdownSink));

    // What the ramp itself costs, before any error is corrected.
    //
    // The ramp is a straight line in HEIGHT, so following it is not free: as the
    // vehicle descends the sink it is asked for weakens, and weakening a sink
    // requires a steady upward acceleration for the whole descent. Differentiate
    // the line and it falls out with no constant to choose:
    //
    //   hdot_ref = -(S1 + (h/top)(S0 - S1))
    //   d(hdot_ref)/dh = -(S0 - S1)/top
    //   d(hdot_ref)/dt = -(S0 - S1)/top * hdot
    //
    // and hdot is negative, so the result is positive. For the flight of
    // 2026-08-27: S0 = 8.08 m/s, S1 = 1.0, top = 29.9 m, hdot about -5, which is
    // +1.18 m/s2 needed continuously.
    //
    // Nothing was supplying it. The feed-forward further down is built from
    // referenceSlope, which is the GLIDE SLOPE, and inside the hold the vehicle
    // is not on the glide slope any more - it is on this ramp. The shallow slope
    // is 1.5 degrees and near enough straight, so that term contributes about
    // zero exactly where 1.18 m/s2 is wanted.
    //
    // Measured without it: the loop tracked well from 30 m down to 18 m, then at
    // 18.3 m the vehicle was 0.43 m/s SLOWER than the reference, the loop
    // correctly commanded it to sink faster - vacc went +1.94 to -0.29, angle of
    // attack 1.09 to 0.53 - and from that moment it was always behind. By 12.5 m
    // it was 1.08 m/s fast, by 8.1 m 1.71 m/s fast. Nothing was saturated: the
    // load factor stayed between 1.00 and 1.33 g the whole way down. It was not
    // short of authority, it was short of a term.
    //
    // The last fifteen metres then took 4.5 s instead of 6, and at 148 m/s that
    // is 240 m of runway - which is the touchdown point arriving about 250 m
    // short of the 670 m aim point on every flight measured today.
    inSinkHold = true;
    if (sinkHoldTop_ > 0.0) {
      // The vehicle's own vertical rate, formed here rather than taken from
      // hdot, which is not declared until further down. Same expression the
      // latch above uses, without the sign flip and the floor.
      const double hdotNow = speed * std::sin(state.fpa);
      sinkHoldAccel = -(sinkHoldEntry_ - kTouchdownSink) / sinkHoldTop_ * hdotNow;
    }
  }

  // On final the reference always descends. It may never ask for level flight
  // and it may never ask for a climb.
  //
  // Every way this guidance has found to lift the vehicle off its own approach
  // went through the reference asking for it: an unsigned range that grew past
  // the threshold and took the reference altitude up with it, a glide slope
  // floor that fired over the runway, a flare curve flattening to nothing. One
  // bound closes all of them, because none of them can express itself except as
  // a commanded sink rate at or above zero.
  //
  // A minimum of one metre per second also ends the float. A vehicle told to
  // hold zero sink holds it, and then lands wherever its speed finally runs
  // out: on 2026-08-25 that was three and a half kilometres along the runway at
  // 64 m/s against a design of 150.
  if (leg_ == Leg::Prefinal || leg_ == Leg::Flare) {
    hdotRef = std::min(hdotRef, -kMinimumSink);
  }
  const double hdot = speed * std::sin(state.fpa);

  // Measure what the last command actually bought.
  //
  // The difference of the sink rate over one step is the vertical acceleration
  // the vehicle achieved; the residue against what was asked is the part the
  // force inversion did not deliver. Filtered rather than used raw, because it
  // is a difference of a measured rate and a single step of it means little.
  //
  // Only while airborne and only on a sane step: on the ground the sink rate is
  // meaningless, and a step from a time acceleration change would otherwise
  // enter the estimate as a spike.
  // Estimated and applied ONLY on the final approach, because that is the only
  // place it has been shown to be an estimate.
  //
  // Measured on the 400 km deorbit, the fraction of samples where the estimate
  // was sitting on its own clamp:
  //
  //     alignment turn   36 per cent, and 47 with a saturation gate added
  //     final straight   19 per cent
  //     flare below 30 m  0 per cent, reading -0.397 m/s2 against a shortfall
  //                       measured independently at -0.394
  //
  // A term that spends half the alignment turn on its bound is not measuring
  // anything; it is a bias generator with a limiter. Gating it on whether the
  // vertical command was saturated does not help - that was tried and made it
  // worse - so the cause is not the limiter but the manoeuvre: around the cone
  // the bank, the reference and every bound are all moving, and a difference of
  // a differentiated sink rate under those conditions is noise.
  //
  // On the straight and in the flare the vehicle is doing one thing, the
  // estimate is quiet, and the correction it supplies is worth 0.5 m/s of sink
  // at touchdown. So that is where it is used and nowhere else.
  const bool biasApplies = leg_ == Leg::Prefinal || leg_ == Leg::Flare;
  if (!biasApplies) verticalAccelBias_ = 0.0;
  if (biasApplies && haveLastVertical_ && dt > 1e-3 && dt < 1.0 &&
      !state.onGround && heightAboveRunway > 0.0) {
    const double achieved = (hdot - lastHdot_) / dt;
    const double residue = achieved - lastVerticalAccel_;
    const double alpha = dt / (kAccelBiasTime + dt);
    verticalAccelBias_ =
        std::clamp(verticalAccelBias_ + alpha * (residue - verticalAccelBias_),
                   -kAccelBiasLimit, kAccelBiasLimit);
  }
  lastHdot_ = hdot;
  haveLastVertical_ = true;

  // No special case for the flare. It is part of referenceAltitude now.
  //
  // Three attempts at a separate flare law lived here and all three failed in
  // the same way: a second curve that disagreed with the first. The rate came
  // off one geometry and the height off another, and the controller between
  // them split the difference, which on 2026-08-25 was a hundred and eighty
  // metres of it. Written into the reference the flare cannot disagree with the
  // path, because it IS the path, and referenceAltitudeRate is its derivative
  // rather than a second opinion about it.

  terminal_.referenceAltitude = href;
  terminal_.altitudeError = heightAboveRunway - href;

  // Nominal command is on altitude. The energy bounds produce alternative
  // commands of the same form, and the median picks whichever is binding: the
  // altitude command while inside the corridor, the violated bound outside it,
  // with no mode switch. Section 3.1.
  const double inFlare = leg_ == Leg::Flare;
  // Three scales, not two, because the final straight is neither the terminal
  // area nor the flare.
  //
  // The bandwidth is sized against the largest error worth answering at full
  // authority, and that error is not the same size in all three. In the terminal
  // area it is the height the whole approach spans, 2875 m for this geometry.
  // In the flare it is a TENTH of the flare entry height. On the straight it is
  // the height of the flare entry: an error larger than that cannot be brought
  // back onto the path before the flare begins, so there is nothing to be
  // gained by treating it as recoverable.
  //
  // Sized on the terminal-area error the straight got wn = 0.0716 rad/s, which
  // settles in 4/(zeta wn) = 62 s against a final approach that lasts 67. The
  // loop could work an error off exactly once, and the standing offset that
  // produced was measured on 2026-08-25: the vehicle tracked the glide slope
  // smoothly all the way down and sat 273 m under it at worst and 17 m under it
  // at the threshold, which moved the touchdown 128 m SHORT of the runway.
  //
  // The glide slope is not a bound to stay above. It is a path to be held, and
  // holding it needs a loop that can settle inside the approach.
  const double onStraight = leg_ == Leg::Prefinal && !inFlare;
  const double wnUse = inFlare ? flareFrequency_
                     : onStraight ? finalFrequency_
                                  : verticalFrequency_;
  // The flare saturates at the error its own frequency was sized against, which
  // is kFlareErrorFraction of the flare entry height and not the whole of it.
  //
  // verticalCommand exists to make one promise: a full-scale error asks for
  // exactly the load allowance and no more. That holds only if the clamp and the
  // frequency name the same error. This branch used to clamp at the whole of the
  // flare entry, 800 m, while flareFrequency_ is built from a tenth of it, 80 m,
  // so the proportional term could ask for TEN TIMES the allowance - the one
  // thing the saturation exists to prevent.
  //
  // The claim that used to be here, that the flare frequency is the arc's own
  // duration, is also not what configure() does: it derives the frequency from
  // the allowance and the fraction, and says so where it does it.
  // The straight is sized on an EIGHTH of the flare entry height.
  //
  // Sized on the whole of it the loop runs at 0.136 rad/s and settles in about
  // thirty-three seconds, which is inside the straight but only just: measured
  // on 2026-08-26 a sixty-six metre error took from 1400 m down to 260 m to
  // close. A quarter of the height is 0.27 rad/s and settles in seventeen, and
  // flown that way it held the whole straight within four metres with no sign
  // of a limit cycle - so an eighth, 0.38 rad/s and twelve seconds, is the next
  // step and the margin below the airframe mode is still a factor of thirteen.
  //
  // This is a choice and it has a price. The bandwidth cannot be raised without
  // limit: at 16 kPa the airframe's own short period sits at 0.82 Hz, and a
  // loop taken close to it drove a limit cycle with the elevator on both stops
  // - flown on 2026-08-26 before the reference and the integral were fixed. So
  // 0.27 rad/s is deliberately a factor of nineteen below that mode rather than
  // as fast as the arithmetic would allow, and it must be re-flown if the
  // approach speed or the geometry changes.
  // The flare clamp is the error its frequency was sized against, and until now
  // it was ten times that.
  //
  // verticalCommand saturates the position error at exactly the error the
  // frequency was chosen for, so that a full-scale error asks for exactly the
  // load allowance and no more. Every branch honours that except the flare:
  // flareFrequency_ is built at :746 from kFlareErrorFraction * flareEntry, 80 m
  // for this vehicle, while sizeUse here was the whole flareEntry, 800 m. The
  // proportional term could therefore ask for ten times the allowance, which is
  // the one thing the saturation exists to prevent.
  const double sizeUse = inFlare
                             ? std::max(kFlareErrorFraction * geometry_.flareEntry, 1.0)
                         : onStraight ? std::max(0.125 * geometry_.flareEntry, 1.0)
                                      : sizingAltitudeError_;
  // The reference's OWN vertical acceleration, fed forward.
  //
  // On a straight line the reference has none and this is zero. On the flare arc
  // it is the whole manoeuvre, and a second-order tracker asked to produce it
  // out of its error term must first BUILD an error to work from. That lag is
  // proportional to the curvature and it is what the recordings show: through
  // the flare the vehicle ran three to nine metres under the path, closing
  // steadily but never caught up until the arc flattened out at twenty-seven
  // metres. It was not an offset - it was the loop permanently one step behind
  // a path that was bending away from it.
  //
  // Fed forward, the loop only has to correct the error, which is what it is
  // for. Differentiated along the path rather than in time: the reference sink
  // is -Vg slope(r), so its rate of change is -Vg d(slope)/dr times dr/dt, and
  // dr/dt is -Vg. No new constant appears - it is the same slope function the
  // height and the rate already come from.
  const double groundSpeed = speed * std::cos(state.fpa);
  double referenceAccel = 0.0;
  if (inSinkHold) {
    referenceAccel = sinkHoldAccel;
  } else if (groundSpeed > 1.0) {
    const double step = 10.0;
    const double ahead = referenceSlope(hacGeometry(), std::max(referenceRange - step, 0.0));
    const double here = referenceSlope(hacGeometry(), referenceRange);
    // d(hdot_ref)/dt = -Vg (dslope/dr)(dr/dt), and dr/dt = -Vg because the range
    // CLOSES, so the two signs cancel and the result is +Vg^2 dslope/dr. The
    // slope grows with range, so on the flare arc this is positive: the line is
    // levelling out and its sink is weakening.
    //
    // Written the other way round first time, which is the same magnitude
    // pushing the wrong way. Flown, the lag through the flare went from nine
    // metres to twenty and a half.
    referenceAccel = (here - ahead) / step * groundSpeed * groundSpeed;
  }

  // The measured shortfall goes in with the feed-forward, because that is what
  // it is: a correction to the force inversion, known from the last cycle, not
  // an error signal to be regulated. Adding it to the integral instead would
  // make it fight the integral's own anti-windup.
  const double nominal =
      verticalCommand(href - heightAboveRunway, hdotRef - hdot, wnUse, sizeUse) +
      verticalIntegral_ + referenceAccel - verticalAccelBias_;
  const double upper = verticalCommand(terminal_.maxEnergy - energy, hdotRef - hdot);
  const double lower = verticalCommand(terminal_.minEnergy - energy, hdotRef - hdot);
  const double energyLimited = median(nominal, upper, lower);

  // Second midval, cascaded ABOVE the energy pair rather than placed beside it.
  // Section 3.1 is explicit about the order and about why: regardless of the h
  // or E/W situation a higher priority is NZ(qbar), because if energy were low
  // it would only go lower were qbar allowed below qbarmin. A fourth candidate
  // inside the first median would let the energy bound outvote the airspeed
  // bound, and an energy shortfall is exactly the case that spends the last of
  // the airspeed on height. That trade cannot be undone: height can be bought
  // back, airspeed below the lift peak cannot.
  //
  // Both bounds are stated as an altitude budget, through the document's own
  // identity E/W = h + qbar/(rho g): the height the vehicle may still climb
  // before the airspeed reaches its floor, and the height it must give up
  // before the airspeed reaches its ceiling. Written that way they pass through
  // the same second order controller with the same frequency, damping and rate
  // error as the other three, so the cascade is exactly a clamp on the altitude
  // error the loop is allowed to see. No new gain, no new state, no dynamics.
  terminal_.minDynPressure = stallDynPressure(state, manoeuvreBank(lastBank_));

  // The floor is the edge of flight and nothing else. Raising it to the
  // approach speed was tried on 2026-08-25 and is a trap.
  //
  // The branch this feeds is not a speed command. It is stated as the height
  // the vehicle may still climb before its airspeed would reach the floor,
  // (q - qmin)/(rho g), and it enters the median as a CAP on the pull-up. Put
  // the floor at the speed the approach is designed to fly and that cap becomes
  // the size of the speed margin itself, which is small by construction: the
  // approach is meant to be flown near its design speed, so the margin above
  // the floor is meant to be small.
  //
  // Measured: the cap came out at 350 m against an altitude deficit of 345 m,
  // the two commands landed on top of each other, the dynamic pressure branch
  // won the median, and the vehicle flew forty seconds parallel to its glide
  // slope and three hundred metres beneath it at a negative angle of attack.
  // The speed margin had been converted into a permanent altitude deficit.
  //
  // Worse, the integral below only accumulates while the altitude command is
  // the one governing, so throughout those forty seconds the one term that
  // could have removed the offset was frozen by the bound that created it.
  //
  // The airspeed on the approach is the glide slope's job. A slope steeper than
  // the vehicle's equilibrium makes it gain speed on the way down, which is the
  // reason the slope is a configured choice; a floor that forbids descending
  // cannot make speed, it can only forbid the height that would have bought it.
  double verticalAccel = energyLimited;
  double qFloorCommand = energyLimited;
  if (state.density > 0.0 && terminal_.minDynPressure > 0.0) {
    // Ceiling from the vehicle's own structural limit, not from a new number,
    // and ordered against the floor so the outer median is always a clamp.
    const double qCeiling = std::max(vehicle_.maxDynPressure, terminal_.minDynPressure);
    const double perMetre = std::max(state.density * g0, 1e-6);
    qFloorCommand = verticalCommand(
        (state.dynPressure - terminal_.minDynPressure) / perMetre, hdotRef - hdot);
    const double qCeilingCommand =
        verticalCommand((state.dynPressure - qCeiling) / perMetre, hdotRef - hdot);
    verticalAccel = median(energyLimited, qFloorCommand, qCeilingCommand);
  }

  // On final the vertical channel flies the glide slope and nothing else.
  //
  // Every bound above is a statement about energy: how much may still be
  // spent, how much may still be stretched, how much climb the airspeed
  // margin will bear. All of them belong to the part of the approach where
  // energy can still be traded for range, and by the final straight that part
  // is over. There is no range left to trade for and no time to trade in. What
  // remains is a line to the threshold, and either the vehicle is on it or it
  // lands somewhere else.
  //
  // The cost of leaving them in is not theoretical. The bounds are formed from
  // the same second order law as the altitude command, so their outputs are
  // commensurate with it, and any one of them can win the median by a margin
  // too small to mean anything. On 2026-08-25 the airspeed branch beat the
  // altitude branch by a few tenths and held the vehicle three hundred metres
  // under its glide slope for forty seconds while its angle of attack went
  // negative.
  //
  // Excess airspeed is the speedbrake's business, and the speedbrake is
  // already doing it. The one bound kept here is the stall, and it is kept as
  // a protection rather than as a constraint to be optimised against: it acts
  // only when the airspeed floor is actually breached, not as a standing cap
  // on how much the vehicle may correct.
  // ON THE STRAIGHT THE PITCH CHANNEL BELONGS TO THE GLIDE SLOPE AND TO
  // NOTHING ELSE.
  //
  // The energy has to be right by the time the vehicle rolls out. That is what
  // the alignment phase is for: the S-turn, the size of the spiral and the
  // speedbrake all exist to deliver the vehicle to the rollout point with the
  // energy the approach needs. Once it is on the straight that work is over,
  // and the straight is flown, not negotiated.
  //
  // So from here the attitude answers the reference altitude and its rate, and
  // any residual energy error is the speedbrake's to spend. Nothing else may
  // touch the attitude - not the energy corridor, not the best glide floor, not
  // the steepest path bound - because every one of those was written for a
  // vehicle that still had range to trade, and on the straight there is none.
  //
  // Two protections survive, and they are protections rather than objectives:
  // the vehicle may not be flown below flying speed, and it may not be flown
  // below the shallow line, because there is no case in which either is right.
  const bool onFinal = leg_ == Leg::Prefinal || leg_ == Leg::Flare;
  if (onFinal) {
    verticalAccel = nominal;
    if (state.dynPressure < terminal_.minDynPressure) {
      verticalAccel = std::min(verticalAccel, qFloorCommand);
    }
  }

  bool belowSlope = false;

  // The shallow line is a FLOOR, not a suggestion.
  //
  // Everything below it lands short. The flare curve is the intended path and
  // the vehicle should be on it, but if it ends up beneath the shallow line
  // there is no case in which continuing down is right, whatever the curve or
  // the loop happen to be asking for. So the shallow line enters as a bound and
  // not as another term to be weighed: a command that would hold the vehicle
  // under it is replaced by one that brings it back.
  //
  // Measured on 2026-08-25: the vehicle settled twenty-four metres below the
  // flare and held there for its whole length, tracking steadily, and every
  // approach that did that landed short of the threshold.
  //
  // It applies only while the vehicle is still SHORT of the threshold and still
  // has height to lose. predicted is an unsigned range: the moment the vehicle
  // crosses the threshold it starts growing again, and with it the height of
  // the shallow line, so a floor left running past that point tells a vehicle
  // three metres over the runway that it is below its glide slope and commands
  // a climb. Flown on 2026-08-25 it did exactly that, lifting off the flare
  // instead of completing it.
  // Short of where the shallow line meets the ground, which is the aim point
  // and not the threshold: the line is still a floor over the first stretch of
  // runway, because that stretch is still part of the approach.
  // THE WHOLE PATH IS A FLOOR, not only its last two hundred metres.
  //
  // This used to bound the vehicle against the shallow line alone, which is the
  // final few hundred metres of a twelve kilometre approach. Everywhere above it
  // the reference was a target to be tracked symmetrically, and a symmetric loop
  // against a moving reference leaves a standing offset.
  //
  // Measured on 2026-08-25: the vehicle held fourteen to twenty metres BELOW the
  // reference for the whole of the final approach, tracking it smoothly the
  // whole way. It never oscillated and it never recovered. The shallow line aims
  // 670 m past the threshold, so a standing seventeen metres low moves the
  // touchdown 17/tan(1.5 deg) = 650 m earlier: it touched down 128 m SHORT of
  // the threshold instead of 670 m past it.
  //
  // The offset is not a tuning failure. The loop bandwidth is derived and
  // correct at 0.0716 rad/s, and its integral simply cannot work off an offset
  // inside the seventy seconds a final approach lasts. Raising the gain would
  // break the derivation to fix a symptom.
  //
  // Below the path there is no case in which continuing down is right, so the
  // path enters as a BOUND and not as another term to be weighed.
  //
  // A BOUND, not another term. Below the path the vehicle may not sink faster
  // than the path does, and that is a statement about the trajectory rather
  // than a gain to be tuned.
  //
  // It used to compute a correction through the same second-order law as
  // everything else and offer it to a max(). On the final straight the loop
  // runs at 0.136 rad/s, so twenty metres of error asks for 0.0184 * 20 = 0.37
  // m/s^2 - less than the command already standing there - and the max threw it
  // away. The limiter said BELOW SLOPE for the whole approach while having no
  // effect at all.
  //
  // Measured on 2026-08-26, over the last seconds of the steep slope and the
  // transition to the shallow one: the vehicle sat 18.9, 19.5, 20.3, 20.7 m
  // under the path, the error slowly GROWING, with the commanded vertical
  // acceleration at minus 0.45 - still asking for descent. The moment the leg
  // became FLARE and the bandwidth tripled, the same expression produced +2.96
  // and the error began closing immediately.
  //
  // Expressed as the acceleration that stops the sink from exceeding the
  // reference within one step, which needs no bandwidth at all: it is a
  // kinematic bound, limited only by what the load factor allows.
  const bool shortOfThreshold = frame.x < geometry_.touchdownAim;
  if (onFinal && shortOfThreshold && heightAboveRunway < pathHeight) {
    // Reported, not acted on.
    //
    // Two versions of this branch have now been flown and both were wrong in
    // the same way: they tried to fix, with a special case at the boundary,
    // something the main loop was failing at for reasons that had nothing to do
    // with the boundary.
    //
    // The gentle version computed a second-order correction with the straight's
    // own bandwidth, which at twenty metres of error is 0.37 m/s^2 - less than
    // the command already standing there - and lost the max(). It marked the
    // limiter for a whole approach while having no effect at all.
    //
    // The forceful version demanded the entire rate difference within one step,
    // (sinkAllowed - hdot)/dt, which at a tenth of a second is the load factor
    // limit. That is a relay: no authority on one side of the line and all of it
    // on the other, switching every time the vehicle crosses. Flown, the nose
    // snapped up at each crossing and the touchdown sink went from 0.76 to 5.80
    // m/s.
    //
    // The loop's real defects were elsewhere and are fixed: the reference sink
    // rate was overstated by 1/cos(fpa), and the integral was sized on a
    // bandwidth the final straight does not use. A tracker with a correct
    // reference and a correctly sized integral does not need a fence at the
    // line, and a fence at the line cannot substitute for either.
    //
    // The flag stays because being under the path is worth SAYING on the panel.
    belowSlope = true;
  }

  // Never command a vertical acceleration the load factor forbids.
  //
  // The limit existed, but at the wrong end of the chain: aoaForVerticalAccel
  // capped the LIFT it solved for, so the command itself was free to grow
  // without bound and the loop had no way of knowing it was against a stop. On
  // 2026-08-25 the flare asked for 59 m/s2, six g, from an arc designed at 2.2
  // and a vehicle allowed 2.5. The rate term alone accounted for 34 of it: the
  // vehicle entered the arc sinking at 61 m/s against a reference asking 47,
  // and fourteen metres per second of rate error times the flare bandwidth is
  // most of a command that could never be met.
  //
  // A controller that asks for the impossible is not controlling. It is also
  // the reason the integral above kept climbing: nothing told it the demand was
  // already past what the wing can produce.
  //
  // The bound is the load allowance, the same one the arc is drawn at: level
  // flight costs one g of the vehicle's lift and what remains is what can be
  // spent on curving the path.
  //
  // The two ends of that bound are NOT the same number, and treating them as one
  // put about five metres per second squared of command permanently out of
  // reach.
  //
  // Upward the allowance is right: level flight spends one g of the wing's lift
  // and what is left over, (n-1) g, is what curves the path up. Downward the
  // only thing the vehicle can do is stop lifting, and with the lift at zero the
  // vertical acceleration is exactly -g. Reaching -(n-1) g downward would take
  // NEGATIVE lift of half a g, which aoaForVerticalAccel refuses in as many
  // words - "Negative lift is never a terminal command" - and then silently
  // truncates to zero.
  //
  // So with maxLoadFactor 2.5 the command was allowed to -14.73 while the
  // vehicle could deliver -9.82, and the difference vanished with nothing said.
  // The loop went on asking, the anti-windup below never saw a saturation
  // because by its own test the command was inside the bound, and the MFD's
  // limiter line stayed blank. Measured on the flight of 2026-08-27, where the
  // reference stepped 329 m down at the flare: the command sat on -14.73 and the
  // vehicle flew the zero-lift attitude, which is the failure the file already
  // documents twice elsewhere.
  //
  // Bounded honestly the command can still be met at both ends, the saturation
  // test below means what it says, and the limiter names it when it binds.
  //
  // Both ends stated once, and unconditionally, so that the test that gates the
  // integrator below cannot drift away from the bound the command was clipped
  // with. It did: the clamp went in asymmetric earlier today while the
  // saturation test kept comparing a MAGNITUDE against the upward allowance
  // alone, so downward saturation was never detected and the integral went on
  // winding at the very stop the clamp was written to make honest. With
  // max_load_factor 2.5 the upward bound is 14.72 and the downward one 9.81, so
  // |verticalAccel| never reached 14.72 while pinned at the floor.
  //
  // Unconditional matters too. The clamp used to sit inside maxLoadFactor > 1.0
  // while allowance_ floors at 0.2 g0, so a profile with a load factor of one or
  // less got no clamp at all and, had the gate been keyed to a flag set here, no
  // anti-windup either.
  const double upwardBound = allowance_;
  // (n - 1) g, the same conversion as the upward bound. At n = 0, the wing
  // unloaded, this is -g and the vehicle is in free fall; below that it is
  // pushing down and the profile has to have said so.
  const double downwardBound = (std::min(vehicle_.minLoadFactor, 0.0) - 1.0) * g0;
  const double boundedAccel = std::clamp(verticalAccel, downwardBound, upwardBound);
  const bool onZeroLift = boundedAccel <= downwardBound + 1e-9;
  verticalAccel = boundedAccel;

  // Integrate only while altitude is the quantity actually being regulated.
  //
  // Two conditions, and both are anti-windup rather than caution. The command
  // has to be the one governing: winding up against an error that a bound is
  // deliberately holding open would have the integral fight the bound and win
  // as soon as the bound released. And the flare is excluded because there the
  // reference altitude IS the current altitude by construction, so its error is
  // identically zero and there is nothing for an integral to remove; the flare
  // tracks a sink rate, not a height.
  // The flare is no longer excluded.
  //
  // It was, and for a reason that has since gone: the old flare law set the
  // reference altitude to the vehicle's own altitude, so its error was zero by
  // construction and there was nothing for an integral to remove. The flare is
  // part of the reference path now and its error is as real as any other, so
  // freezing the integral there simply leaves the offset standing. Measured on
  // 2026-08-25: the vehicle held twenty-four metres below the flare for its
  // whole length, steady, with the loop making no attempt on it.
  //
  // Frozen on SATURATION, not on which branch happened to form the command.
  //
  // The test used to be verticalAccel == nominal, which is a different question
  // and answers it wrongly. Any branch that acts - the shallow line floor, the
  // stall protection - breaks that equality, so the integral stopped exactly
  // when a protection was holding the vehicle somewhere it should not be, which
  // is precisely when a standing offset is being created and precisely when the
  // integral is the thing that would remove it.
  //
  // Measured on 2026-08-26, twice, identically: the vehicle settled twenty-six
  // metres under its glide slope, the BELOW SLOPE floor lit and stayed lit for
  // the whole approach from six hundred metres to the ground, the integral was
  // frozen for all of it, and the offset never moved. It touched down 458 m
  // short of the threshold instead of 670 m past it - and 26 m on a one and a
  // half degree line is 990 m of range, which is the whole of the miss.
  //
  // Anti-windup belongs on saturation and nowhere else: while the command is
  // pinned at the load factor limit more integral buys nothing and has to be
  // unwound later. Below that limit the loop can still act, so the integral
  // should still be accumulating.
  //
  // Against the same two numbers the command was clipped with, not against a
  // magnitude. A magnitude test asserts the bound is symmetric, and it is not:
  // upward the wing has (n-1) g of lift to spare, downward it can only stop
  // lifting, which is exactly -g.
  const bool saturated =
      verticalAccel >= upwardBound - 1e-6 || verticalAccel <= downwardBound + 1e-6;
  const double gain = integralGain(wnUse);
  if (!saturated && gain > 0.0) {
    // In the sink hold the height error is zero BY CONSTRUCTION, so the integral
    // has to be driven by the quantity actually being regulated.
    //
    // Below the sink hold entry href is set to heightAboveRunway - the channel
    // has stopped tracking a height and is tracking a sink rate instead - so
    // href - heightAboveRunway is identically zero and the integral cannot move.
    // What is left is a proportional loop on the rate, and a proportional loop
    // leaves a standing offset against anything it does not model.
    //
    // Measured on the 400 km deorbit of 2026-08-28, in the flare:
    //
    //     above the hold, 118 m to 35 m   sink within 0.09 m/s of the reference
    //     the hold begins at 27.9 m       the command steps down 0.23 deg
    //     below it, 22 m to 2 m           sink 0.18, 0.44, 0.49, 0.55 m/s FAST
    //
    // and the offset never comes out, because nothing is integrating. Three
    // flights show the same signature to a hundredth: -0.34, -0.36, -0.38 m/s.
    // Carried to the ground it is the whole of the 177 m the vehicle lands short
    // of its aim point.
    //
    // The 3-DOF model does not show it, and that is consistent rather than
    // contradictory: there aoaForVerticalAccel inverts exactly the force model
    // that then flies, so the feed-forward is perfect and there is no residue to
    // integrate. In Orbiter the two differ a little - gear drag, ground effect,
    // the difference between the tabulated polar and the vessel's own - and a
    // little is all a proportional loop needs to sit off by half a metre a
    // second.
    //
    // No new constant. A rate error of e held for one over the loop frequency
    // IS a height error of e/wn, so dividing by wnUse expresses the rate error
    // in the units the one integral gain already takes.
    const double error = inSinkHold && wnUse > 0.0 ? (hdotRef - hdot) / wnUse
                                                   : href - heightAboveRunway;
    const double bounded = std::clamp(error, -sizeUse, sizeUse);
    verticalIntegral_ = std::clamp(verticalIntegral_ + gain * bounded * dt,
                                   -verticalIntegralLimit_, verticalIntegralLimit_);
  }

  terminal_.speedLimited = verticalAccel == qFloorCommand && verticalAccel != nominal;
  if (onFinal) {
    // On final there is one law and one protection, so the row says which of
    // the two is acting rather than naming a bound that was not consulted.
    terminal_.limiter = belowSlope             ? "BELOW SLOPE"
                        : terminal_.speedLimited ? "STALL"
                                                 : "GLIDE SLOPE";
  } else {
    terminal_.limiter = terminal_.speedLimited           ? "Q MIN"
                        : verticalAccel != energyLimited ? "Q MAX"
                        : energyLimited == nominal       ? "ALT"
                        : energyLimited == upper         ? "E MAX"
                                                         : "E MIN";
  }

  // --- lateral channel ------------------------------------------------------
  double bankLimitFraction = kBankLimitAcquire;
  double bank = 0.0;

  switch (leg_) {
    case Leg::STurn: {
      // Away from the alignment path at the limit until the energy comes down.
      bankLimitFraction = kBankLimitSTurn;
      bank = -hacSide_ * bankLimitFraction * vehicle_.maxBankAngle;
      break;
    }
    case Leg::Acquire: {
      // Proportional to the heading error to the spiral tangent. The gain is
      // dimensionless, so the time constant follows from this vehicle's speed.
      bankLimitFraction = kBankLimitAcquire;
      const double bearingToCentre = target.heading + std::atan2(toCentreY, toCentreX);

      // Which of the two tangents, decided by CHECKING BOTH, not by a sign.
      //
      // A sign rule stood here - aim left of the centre bearing for a right
      // cone, right of it for a left one - and it chose the tangent whose touch
      // point lies BEYOND the rollout point. Measured on the Habana landing of
      // 2026-08-30: the vehicle held the tangent heading faithfully for four
      // hundred seconds, touched the circle at radial 71.6 degrees with the
      // rollout at 90, the remaining sweep came out negative, wrapped to 342,
      // was killed to zero, and the turn it had flown all that way to make
      // degenerated into an instant PREFINAL with 43 degrees of heading still
      // on. The aim law was the one thing everything downstream trusted.
      //
      // So both touch points are computed and each is asked the only question
      // that matters: how much arc is left from you to the rollout point, in
      // the direction this cone is flown. The one with a real arc wins; with
      // both real, the shorter. This is the same handedness-proof move the
      // capture zone's eight-candidate fit uses, and the same lesson as the
      // project rule that signs are measured, not derived.
      const double beta = std::atan2(frame.y - centreY, frame.x - centreX);
      const double alpha =
          std::acos(std::clamp(turnRadius / std::max(distanceToCentre, turnRadius), 0.0, 1.0));
      const double rolloutRadial = std::atan2(-centreY, 0.0);

      double desired =
          target.heading + std::atan2(0.0 - frame.y, -geometry_.finalDistance - frame.x);
      double bestSweep = -1.0;
      for (int candidate = -1; candidate <= 1; candidate += 2) {
        const double touchRadial = beta + candidate * alpha;
        const double sweep = hacSide_ > 0 ? nav::wrapTwoPi(rolloutRadial - touchRadial)
                                          : nav::wrapTwoPi(touchRadial - rolloutRadial);
        // The same bound the range walk uses: a sweep of nearly a full circle
        // is the wrap of having slipped past, not a turn to fly.
        if (sweep >= 1.5 * kPi) continue;
        if (bestSweep >= 0.0 && sweep >= bestSweep) continue;
        const double touchX = centreX + turnRadius * std::cos(touchRadial);
        const double touchY = centreY + turnRadius * std::sin(touchRadial);
        desired = target.heading + std::atan2(touchY - frame.y, touchX - frame.x);
        bestSweep = sweep;
      }
      // Neither tangent has an arc: the vehicle is past the whole geometry, and
      // the fallback above aims at the rollout point so the next cycles bring
      // it back around rather than nowhere.

      const double headingError = nav::wrapPi(desired - state.heading);
      bank = kAcquireHeadingGain * headingError;

      diagnostics_.bearingToHacCentre = bearingToCentre;
      diagnostics_.tangentOffset = alpha;
      diagnostics_.desiredHeading = desired;
      break;
    }
    case Leg::HacTurn: {
      // Radius and radius rate against the spiral, plus the centrifugal feed
      // forward that holds the turn once established. Section 3.12.
      //
      // The limit is the stall-margin bank, used as a limit and nothing else.
      // The nominal circle already sits a full trim travel inside it, so the
      // loop has that whole margin to correct with and needs no allowance
      // invented on top.
      bankLimitFraction =
          vehicle_.maxBankAngle > 0.0
              ? std::min(geometry_.turnBankLimit / vehicle_.maxBankAngle, 1.0)
              : kBankLimitTurn;
      const double radiusError = distanceToCentre - turnRadius;

      // Radial rate: the component of velocity along the outward radial.
      const double radialX = (frame.x - centreX) / std::max(distanceToCentre, 1.0);
      const double radialY = (frame.y - centreY) / std::max(distanceToCentre, 1.0);
      const double velocityX = speed * std::cos(frame.headingError);
      const double velocityY = speed * std::sin(frame.headingError);
      const double radiusRate = velocityX * radialX + velocityY * radialY;

      // Feed forward: the bank that holds this radius at this speed.
      const double holdingBank = std::atan(speed * speed / (g0 * std::max(turnRadius, 1.0)));

      // Second order on the radius error, overdamped as the document specifies.
      const double wn = speed > 0.0 ? std::sqrt(g0 / std::max(turnRadius, 1.0)) : 0.1;
      const double correction =
          (wn * wn * radiusError + 2.0 * kTurnDamping * wn * radiusRate) / g0;

      // Positive bank turns right, and a right hand cone is flown turning
      // right, so the turn takes the sign of the side directly. The S-turn
      // above uses the opposite sign for the opposite reason: it leaves the
      // alignment path rather than following it.
      bank = hacSide_ * (holdingBank + correction);

      // The cone diagnostics, from the TURN leg as well. They were written
      // only by the acquire leg, so the recording froze the moment the turn
      // began - on the flight this file was corrected against, the bearing to
      // the centre and the tangent offset sat at their last acquire values for
      // the whole four-minute failure, exactly where they were needed most.
      diagnostics_.bearingToHacCentre =
          target.heading + std::atan2(toCentreY, toCentreX);
      diagnostics_.tangentOffset = turnAngle;
      diagnostics_.desiredHeading = target.heading;
      break;
    }
    case Leg::Prefinal:
    case Leg::Flare: {
      // Second order on the lateral offset, with the frequency derived from the
      // time the final straight actually lasts rather than from a gain.
      //
      // What this replaces normalised the offset by the alignment radius, a
      // length belonging to a different part of the trajectory. The consequence
      // was measured today: enlarging the alignment circle from 3184 m to
      // 6049 m halved this loop's bandwidth, and the touchdown offset grew from
      // about thirty metres to a hundred and seventy. A gain that moves when an
      // unrelated piece of geometry moves is not a gain, it is a coincidence.
      bankLimitFraction = kBankLimitPrefinal;
      const double lateralRate = speed * std::sin(frame.headingError);
      const double wn = lateralFrequency_;
      const double lateralAccel =
          -(wn * wn * frame.y + 2.0 * kPrefinalDamping * wn * lateralRate);

      // Bank that produces that lateral acceleration. The small angle form
      // would do at these offsets, but the arc tangent costs nothing and stays
      // honest when the loop saturates.
      bank = std::atan(lateralAccel / std::max(g0, 1e-3));
      break;
    }
    case Leg::Rollout:
    case Leg::Stopped:
      bank = 0.0;
      break;
  }

  double bankLimit = bankLimitFraction * vehicle_.maxBankAngle;

  // The same inequality as the airspeed floor, solved for the other free
  // variable. Section 2.4 does this for the structural load factor; here the
  // binding quantity is the lift that is available rather than the load the
  // structure will take, so the limit is the bank whose load factor the dynamic
  // pressure of the moment can still carry.
  //
  // Without it the two channels work against each other exactly when it
  // matters: the alignment turn raises the airspeed floor by 1/cos(bank) at the
  // moment the vertical channel is diving to hold that floor. One inequality,
  // both of its variables.
  if (state.mass > 0.0 && vehicle_.referenceArea > 0.0) {
    const double liftAvailable = state.dynPressure * vehicle_.referenceArea *
                                 vehicle_.aero.maxLift(state.mach) /
                                 (kStallSpeedMargin * kStallSpeedMargin);
    const double weight = state.mass * g0;
    // q S CLpeak / margin^2 >= m g / cos(bank), so cos(bank) >= weight over the
    // lift that is available. With lift to spare the ratio is small and the
    // limit opens to ninety degrees, which is the whole point: this must not
    // bind on a healthy approach.
    if (liftAvailable > 0.0) {
      const double cosBankLimit = std::clamp(weight / liftAvailable, 0.0, 1.0);
      bankLimit = std::min(bankLimit, std::acos(cosBankLimit));
    }
  }

  // Working down to the operational limit as the ground approaches. This is
  // altitude scheduled rather than switched at a threshold, because a step in a
  // limit is a step in the commanded bank on every cycle where the limit is the
  // thing being obeyed, and the roll rate this vehicle has cannot follow one.
  //
  // Linear in height from the schedule altitude, where the phase limit still
  // governs, down to the operational limit at the runway. It only ever reduces
  // the limit, so a phase that already asks for less is left alone.
  if (vehicle_.approachBankLimit > 0.0 && vehicle_.approachBankAltitude > 0.0) {
    const double f =
        std::clamp(heightAboveRunway / vehicle_.approachBankAltitude, 0.0, 1.0);
    const double scheduled =
        vehicle_.approachBankLimit + f * (bankLimit - vehicle_.approachBankLimit);
    bankLimit = std::min(bankLimit, scheduled);
  }

  // Near the ground the binding limit is not the guidance phase but the
  // wingtip. Blend to the geometric clearance limit over the last wingspan
  // of altitude, so the constraint arrives before it is needed rather than
  // as a step at touchdown.
  if (vehicle_.maxLandingBank > 0.0) {
    const double blendHeight = std::max(geometry_.flareEntry, 1.0);
    const double f = std::clamp(heightAboveRunway / blendHeight, 0.0, 1.0);
    const double groundLimit = vehicle_.maxLandingBank;
    bankLimit = std::min(bankLimit, groundLimit + f * (bankLimit - groundLimit));
  }
  // Rate limited to the same figure the entry uses, and for a reason that is
  // not smoothness.
  //
  // This phase did not limit it at all. Measured on the Habana deorbit of
  // 2026-08-28: the commanded bank reached 885 deg/s here - the S-turn exit
  // flipping from +49 to -49 in a single guidance cycle - against 5.00 deg/s at
  // the 95th percentile during the entry, which is exactly the profile figure
  // and shows the entry's limiter working. The vehicle then rolled at up to
  // 43 deg/s trying to follow.
  //
  // The reason it matters is not the roll itself. Two hundred lines above, the
  // turn exit computes when to start rolling out from turnBankNominal divided
  // by THIS SAME max_bank_rate_dps - nine seconds for forty-five degrees. The
  // vehicle was doing it in one. So the exit lead was sized from a rate the
  // vehicle was never flown at, and one number was being used to mean two
  // different things in the same file.
  //
  // Limiting the command here makes that prediction true rather than making the
  // vehicle slower: at the rate the plan states, the roll takes the time the
  // plan assumed.
  const double bankTarget = std::clamp(bank, -bankLimit, bankLimit);
  if (vehicle_.maxBankRate > 0.0 && dt > 0.0) {
    const double maxStep = vehicle_.maxBankRate * dt;
    command.bank = lastBank_ + std::clamp(bankTarget - lastBank_, -maxStep, maxStep);
  } else {
    command.bank = bankTarget;
  }

  // --- attitude and speedbrake ---------------------------------------------
  // What happens when the constraint cannot be met, which is the state the
  // failing run ends in. Below the lift peak at wings level there is no
  // attitude and no bank that holds the vehicle up, so every input to the
  // median saturates the same way and there is nothing left to select between.
  // The document's answer there is bailout, an explicit mode with the qbar
  // constraints frozen at a snapshot. Here it is an explicit recovery.
  //
  // Latched, and the latch is what keeps this from being the mode switch that
  // section 3.1 exists to avoid: entered only on infeasibility, with no margin
  // at all, and left only with the full margin back. The hysteresis band is the
  // square of the margin, so it costs no new constant.
  const double sustainableLift =
      state.dynPressure * vehicle_.referenceArea * vehicle_.aero.maxLift(state.mach);
  const double weightNow = state.mass * g0;
  speedRecovery_ = speedRecovery_
                       ? sustainableLift < weightNow * kStallSpeedMargin * kStallSpeedMargin
                       : sustainableLift < weightNow;
  terminal_.speedRecovery = speedRecovery_;

  // Stated before the branches, so the recording cannot go stale in two of them.
  //
  // These three assignments used to sit inside the third arm - the normal
  // vertical case - and nothing wrote them in the other two. On the rollout and
  // during a speed recovery the columns therefore carried whatever the last
  // normal cycle had left, and read as live numbers. That is how href came out
  // as 1.6 m with the vehicle stopped on the runway, which was then taken as
  // evidence for a runway-elevation defect that does not exist.
  //
  // href and hdotRef are the vertical reference for this cycle whichever branch
  // runs, so they are simply true here. The commanded vertical acceleration is
  // not: the rollout does not command one and the speed recovery flies for
  // airspeed instead, so it starts at zero and the normal branch overwrites it
  // with what it actually asked for.
  diagnostics_.referenceAltitude = href;
  diagnostics_.referenceAltitudeRate = hdotRef;
  diagnostics_.verticalAccelCommand = 0.0;

  if (leg_ == Leg::Rollout || leg_ == Leg::Stopped) {
    command.aoa = 0.0;
    command.speedbrake = 1.0;
    command.gearDown = true;
    speedbrakeIntegral_ = 0.0;

    // On the ground there is no vertical reference, so nothing is published as
    // one.
    //
    // href here would be referenceAltitude(referenceRange), and referenceRange
    // falls back to predicted once the leg is no longer Prefinal or Flare.
    // predicted is an UNSIGNED range, so it starts growing again the moment the
    // vehicle passes the threshold, and takes the reference height up with it -
    // the same failure this file documents against the glide slope floor. The
    // old code hid it by leaving these three assignments inside the normal
    // branch, where the rollout never reached them and the columns simply froze;
    // publishing them honestly made it visible at once. Measured on the flight
    // of 2026-08-27: with the vehicle stopped 2162 m down the runway at 1.5 m,
    // the reference read 234.7 m and rising.
    diagnostics_.referenceAltitude = 0.0;
    diagnostics_.referenceAltitudeRate = 0.0;
  } else if (speedRecovery_) {
    // Fly for airspeed and nothing else. Wings level, because bank is what put
    // the floor up; speedbrake in, because there is no energy to spend; and the
    // attitude of best lift to drag, which buys the most airspeed per metre of
    // height given up. Range cannot be worked on from here, and pretending
    // otherwise is what produced 400 seconds sitting on the lift peak.
    command.bank = 0.0;
    command.aoa = geometry_.bestGlideAoa;
    command.speedbrake = 0.0;
    command.gearDown = heightAboveRunway <= vehicle_.gearDownAltitude;
    speedbrakeIntegral_ = 0.0;
  } else {
    // Two solutions of the same force relation: the attitude the constraint
    // selection asked for, and the attitude that merely holds the altitude
    // reference. The second is the floor, and the reason is the drag polar.
    //
    // Over the whole branch aoaForLift can return with non-negative lift, from
    // the zero lift attitude to the lift peak, this vehicle's drag coefficient
    // rises monotonically with angle of attack at every tabulated Mach. So
    // lowering the commanded lift always lowers the drag, and an energy excess
    // can never be spent by unloading: the vehicle trades height for speed at
    // minimum drag and arrives with the energy it started with. The energy
    // bound is allowed to stop a climb. It is not allowed to push the nose
    // below what holding the reference path already asks for.
    //
    // The second half of the floor is the best glide attitude. Below it the
    // vehicle gives up lift-to-drag and drag together, so nothing there serves
    // range or energy. Section 2.5 calls this losing energy on the backside of
    // the L/D curve and prescribes exactly this remedy.
    //
    // The two combine with min() and not max() so neither can command a climb:
    // whenever the vehicle is fast for its altitude, holding the reference
    // needs less than best glide and the altitude command wins. That is also
    // why a low energy state cannot be hurt by this floor. Low energy wants
    // best glide, so it sits on the floor rather than under it.
    //
    // Applied here and not inside aoaForVerticalAccel because both operands are
    // outputs of that function and so already carry its load factor ceiling; a
    // floor written inside would have to be in newtons, where it can cross that
    // ceiling. Angle of attack is monotone in lift at fixed dynamic pressure,
    // so min and max on attitude are min and max on lift.
    // One exemption, and it is not a loophole: the floor is an argument about
    // ENERGY, so it has no authority when energy is not what is being
    // regulated. If the airspeed floor is the binding constraint the vehicle is
    // not trying to spend energy, it is trying to buy airspeed, and lowering
    // the nose is the only thing that buys it. Leaving the floor in charge here
    // is what it looked like: the vertical channel asked to descend, the floor
    // held the attitude at best glide, and the vehicle ballooned from 1.4 km at
    // 173 m/s to 2.0 km at 79 m/s. The lift stays non-negative either way,
    // which is the bound that keeps the recovery from becoming a bunt.
    diagnostics_.verticalAccelCommand = verticalAccel;
  lastVerticalAccel_ = verticalAccel;
  lastVerticalSaturated_ = saturated;
  diagnostics_.verticalAccelBias = verticalAccelBias_;

  // Said last, because every branch above assigns the limiter unconditionally.
  //
  // Written where the bound is applied, this never reached anyone: the branches
  // a few lines below overwrite terminal_.limiter on every path, so the vehicle
  // could fly the zero-lift attitude with the panel reading GLIDE SLOPE and the
  // recording agreeing with the panel. Flying on a stop while the instrument
  // names a different constraint is the failure this project has spent the day
  // removing from other columns.
  //
  // It wins over the others because it IS the binding one: past this stop the
  // wing has nothing left to give and whatever the other limiters wanted is not
  // available to them either.
  if (onZeroLift) {
    terminal_.limiter = "ZERO LIFT";
  }

    // In the flare the attitude loop is told to treat three degrees as full
    // scale rather than fifteen, so it spends the authority the flare needs
    // within the seconds the flare lasts. Measured without it: commanded five
    // degrees, achieved two and a third, elevator at twenty nine per cent and
    // nothing saturated anywhere.
    if (leg_ == Leg::Flare) command.attitudeSaturationError = kFlareAttitudeError;

  const double aoaCommanded = aoaForVerticalAccel(state, verticalAccel, command.bank);
    command.aoa = aoaCommanded;
    // Never below best glide while there is still air to fly through.
    //
    // The floor used to be min(aoaNominal, bestGlideAoa), and aoaNominal comes
    // out of the same aoaForVerticalAccel, which truncates negative lift to
    // zero. So whenever the nominal branch also wanted a pushover, the floor
    // became the zero-lift attitude itself and the test aoaCommanded < aoaFloor
    // compared a number against itself. The protection was absent in exactly
    // the case it existed for.
    //
    // Measured on 2026-08-25: at the terminal handover the channel asked for
    // -2.0 degrees, the zero-lift row of the table, held it for seventy
    // seconds, and the vehicle went from -2.6 degrees of flight path angle to
    // -20.7 and hit the ground at 253 m/s.
    //
    // Unloading the wing does not spend energy. It trades height for speed at
    // the vehicle's minimum drag and conserves the total, which is the opposite
    // of what a surplus needs. Energy is spent by the speedbrake and by the
    // alignment turn, and both of those already exist and are already sized for
    // it. The pitch channel's job is to fly the reference, and its floor is the
    // attitude at which the vehicle glides best.
    // ...but ONLY while the vehicle is short of energy.
    //
    // Best glide is the attitude of maximum lift-to-drag, which is to say
    // minimum drag and maximum range per metre of height. That is exactly right
    // for a vehicle that cannot reach the runway and exactly wrong for one that
    // has too much energy to get rid of, and applying it unconditionally pins
    // the second case in the most economical attitude the vehicle owns.
    //
    // Measured on 2026-08-25: the glider took handover with 12.5 km of surplus,
    // held 5.0 degrees for the entire terminal phase with the speedbrake fully
    // out, and never worked any of it off. At 8 km and 145 m/s that attitude
    // carries 128.6 kN of lift against 119.7 kN of weight - the wing was
    // holding the vehicle up, so it could not come down at all, and it floated
    // above its own glide slope until its speed ran out.
    //
    // The vehicle's own table at Mach 1.4: Cd is 0.0676 at five degrees and
    // 0.3893 at twenty, a factor of 5.8, against a speedbrake worth 0.0444.
    // Attitude is by far the larger drag lever here and this floor was holding
    // it at the wrong end of its range.
    //
    // The protection that IS needed is against unloading the wing to nothing,
    // and aoaForVerticalAccel already provides it: it truncates negative lift
    // to zero, so the command can never ask the vehicle to push.
    // Never steeper than the steepest path this approach ever asks for.
    //
    // The floor below protects a vehicle that is short. This protects one that
    // is long, and it is the one that was missing: with the wing unloaded the
    // vertical channel will happily go on asking for more descent, because less
    // lift always buys more descent and nothing in the loop knows when to stop.
    // On 2026-08-25 it asked for the zero-lift attitude, held it for seventy
    // seconds, and the flight path went from -2.6 degrees to -20.7 and stayed
    // there until the ground.
    //
    // The bound is the outer glide slope, because that is the steepest descent
    // the geometry is ever designed to fly. Anything past it is not an approach.
    // Expressed as a sink rate, because that is what the channel is tracking,
    // and converted back through the same second-order law so it composes with
    // everything else rather than fighting it.
    const double steepestAllowed = -speed * std::tan(geometry_.outerGlideSlope);
    //
    // And a second bound beside it, which is the one that stops the overshoot.
    //
    // The slope bound is a fixed ANGLE and knows nothing about the height still
    // to be given away. A vehicle high on the approach may legitimately descend
    // steeply while it has height to spare, and must have stopped descending
    // steeply by the time it has none - and the first bound cannot express the
    // difference, so it either forbids the dive or permits it all the way onto
    // the reference. It permits it: on the Habana approach of 2026-08-28 the
    // vehicle dived to -61.0 degrees and crossed the reference still doing
    // 226 m/s of sink, then overshot 2729 m below it.
    //
    // What is missing is the arrival condition. To reach the reference with the
    // reference's own sink rate rather than crashing through it, the EXCESS
    // sink over that reference has to be arrestable in the height remaining:
    //
    //     (hdot - hdot_ref)^2  <=  2 a dh
    //
    // with a the vertical acceleration the load factor allows. Hold to that and
    // the pull-out always fits inside the limit, which is the point: the load
    // factor stops being something the loop runs into and becomes the thing
    // that sets how fast it may descend.
    //
    // Same correction as the S-turn exit of 2026-08-28, in the other axis:
    // bound the manoeuvre by where it will END rather than by where it is. A
    // bound on the present angle can only react; a bound that charges the
    // arrest anticipates, and anticipating is the whole of what "start pulling
    // earlier" means.
    // What the vehicle can ACTUALLY pull here, which is not the design
    // allowance.
    //
    // allowance_ is (n-1) g from the profile: a statement about what the
    // structure and the crew are rated for. It is an upper bound on what may be
    // asked, not a promise that it can be delivered. At low dynamic pressure the
    // wing cannot produce it at all - the most it can give is q S CLmax over the
    // mass, less the one g that holds the vehicle up - and the capture bound
    // below is only honest if it uses the smaller of the two.
    //
    // The wider caution, which the project owner stated on 2026-08-29 and which
    // applies to every steady-state formula in this file: only a few segments of
    // this flight are in equilibrium and most of it is a transient. A constant
    // substituted for a quantity that varies is a assumption, and here it was
    // the difference between a bound that can be met and one that cannot.
    //
    // The instantaneous value is used rather than a predicted one, and that is
    // the conservative direction: dynamic pressure RISES on a descent, so a
    // bound computed now is tighter than the one the vehicle will actually be
    // able to fly. Erring toward starting the pull-out early is the whole point
    // of the bound.
    double pullAvailable = allowance_;
    if (state.mass > 0.0 && vehicle_.referenceArea > 0.0) {
      const double clPeak = vehicle_.aero.maxLift(state.mach);
      const double g = nav::gravity(planet_, state.radius);
      const double liftLimited =
          state.dynPressure * vehicle_.referenceArea * clPeak / state.mass - g;
      pullAvailable = std::min(allowance_, std::max(liftLimited, 0.0));
    }

    double captureLimit = steepestAllowed;
    const double heightToGive = heightAboveRunway - href;
    if (!onFinal && heightToGive > 0.0 && pullAvailable > 0.0) {
      captureLimit = hdotRef - std::sqrt(2.0 * pullAvailable * heightToGive);

      // The other side of it, which an upper bound alone does not give.
      //
      // Descending no faster than the arrest allows guarantees no overshoot and
      // guarantees nothing about ARRIVING. An asymptote can converge and still
      // reach the flare with height left over, which is a different way to miss
      // the approach. So the descent also has a floor: to lose this much height
      // by the transition to the shallow slope, the mean excess sink over the
      // reference cannot be less than the height divided by the time left.
      //
      // The two bounds are compatible exactly when
      //
      //     dh  <=  2 a R^2 / V^2
      //
      // and when they are not, the state is one from which the approach cannot
      // be flown inside the load limit. That is a fact about the arrival rather
      // than about this loop, and it belongs in a refusal the planner makes
      // before the flight - not in a clamp here that would quietly pick one
      // bound over the other. For now it is announced, so a flight that reaches
      // such a state says so.
      const double rangeToTransition = std::max(referenceRange - geometry_.flareStart, 1.0);
      const double timeLeft = speed > 1.0 ? rangeToTransition / speed : 0.0;
      if (timeLeft > 1.0) {
        const double neededExcess = heightToGive / timeLeft;
        const double allowedExcess = std::sqrt(2.0 * pullAvailable * heightToGive);
        if (neededExcess > allowedExcess) {
          terminal_.limiter = "NO CAPTURE";
        } else {
          // Descend at least fast enough to arrive, which is what stops the
          // asymptote from running out of approach.
          captureLimit = std::min(captureLimit, hdotRef - neededExcess);
        }
      }
    }
    const double steepest = std::max(steepestAllowed, captureLimit);
    if (!onFinal && hdot < steepest) {
      const double recover = verticalCommand(0.0, steepest - hdot, wnUse, sizeUse);
      command.aoa = std::max(command.aoa, aoaForVerticalAccel(state, recover, command.bank));
      terminal_.limiter = "TOO STEEP";
    }

    // ...and only while the vehicle is not ALREADY above its path.
    //
    // Short of energy and below the path is the case the floor is for: stretch
    // the glide and reach. Short of energy and ABOVE the path is a different
    // vehicle entirely - it is high and slow, and what it needs is to trade the
    // height it has for the speed it has not.
    //
    // Measured on 2026-08-25 on short final: 1100 m against a reference of 367,
    // 130 m/s against an approach speed of 180, and an energy error of -66 m.
    // The floor read the sign of that error, held five degrees, and at that
    // dynamic pressure five degrees carries more than the vehicle's weight. So
    // it climbed - 1080 m to 1261 - while its speed fell from 124 to 69.
    // KNOWN AND NOT YET FIXED, 2026-08-28: this floor and the TOO STEEP bound
    // above it form a limit cycle around the alignment turn.
    //
    // Neither bound is misbehaving. Each does exactly what it was written to do.
    // The trouble is that the reference descends faster around the cone than the
    // vehicle can follow at best glide, so the pair take turns saturating.
    //
    // Measured on the 400 km entry, over the alignment turn, by limiter:
    //
    //   ALT        200 samples   reference -59.0 m/s, flown -56.1   miss  +2.9
    //   BACKSIDE   141 samples   reference -60.0 m/s, flown -27.1   miss +32.9
    //   ZERO LIFT   37 samples   reference -58.9 m/s, flown  +10.2  miss +69.1
    //   TOO STEEP   96 samples   reference -56.9 m/s, flown -72.5   miss -15.6
    //
    // Where the channel is free to fly its reference it tracks it to three
    // metres per second. Where a bound is in charge it misses by thirty to
    // seventy, first one way and then the other, and the height error swings
    // 1148 m peak to peak in Orbiter and 838 m in the 3-DOF model - the same
    // phenomenon at the same magnitude, which is what makes it fixable on the
    // bench now rather than only in the simulator.
    //
    // The fix is NOT a gain and must not be guessed at. Either the reference
    // around the turn has to ask for a descent the vehicle can actually fly at
    // its energy state, or the turn has to be entered with the energy to fly the
    // reference as written. That is a decision about the terminal energy plan,
    // and harness/sweep.py can now score any answer to it against 36 cases.
    const bool shortOfEnergy = terminal_.energyError < 0.0;
    const bool belowPath = heightAboveRunway <= href;
    if (!onFinal && shortOfEnergy && belowPath && heightAboveRunway > geometry_.flareEntry &&
        geometry_.bestGlideAoa > 0.0 && command.aoa < geometry_.bestGlideAoa) {
      // This floor drives a limit cycle around the alignment turn, it is known,
      // and capping it was TRIED AND SCORED WORSE. Both measurements below,
      // because the next person to look at this will see the cycle first and
      // reach for the same cap.
      //
      // The cycle, from the 3-DOF model, one pass:
      //
      //     t 2196  BACKSIDE fires, sinking 65 m/s, 424 m below the path
      //     t 2207  sinking 15 m/s
      //     t 2210  CLIMBING at 5 m/s, ZERO LIFT now the binding limit
      //     t 2220  370 m ABOVE the path, the channel diving to catch it
      //     t 2228  TOO STEEP fires at 72 m/s of sink
      //     t 2236  back below the path, BACKSIDE again
      //
      // Period 52 s, amplitude plus and minus 420 m. It is this floor and not an
      // energy state: entry energies of +153, +14, +13 and +144 m all give a
      // swing of 811 to 903 m.
      //
      // The mechanism is real. Best glide is an ATTITUDE, about five degrees,
      // and five degrees at the eleven kilopascals of the alignment turn carries
      // 2.3 times the vehicle's weight, so the floor does not stretch the glide,
      // it pulls up.
      //
      // The obvious cap - min(bestGlideAoa, the attitude that holds the flight
      // path level) - does exactly what it says locally: the vehicle stops
      // climbing in the turn, the swing falls from 811-903 m to 465-763 m, and
      // ZERO LIFT and TOO STEEP stop firing at all. And it is worse where it
      // matters. Scored over the 36 case dispersion grid:
      //
      //     as it stands   worst cost   133.3   mean  22.9   0 failures
      //     with the cap   worst cost 15097.8   mean 439.4   0 failures
      //                    worst case lands 75.8 km short and 55.0 km off
      //
      // Capped, the floor binds for the whole turn, so the vehicle can no longer
      // stretch its glide when it is genuinely short - and at the near end of
      // the footprint that is what it needs. A local cycle of 800 m costs less
      // than not reaching the runway.
      //
      // So the cycle stays until somebody finds a change that improves both
      // numbers. It is not a gain to be twiddled: the fix has to be either a
      // reference around the turn that asks for a descent the vehicle can fly at
      // its energy state, or an entry to the turn with the energy to fly the
      // reference as written.
      command.aoa = geometry_.bestGlideAoa;
      terminal_.limiter = "BACKSIDE";
    }

    // Pitch attitude is roughly the angle of attack plus the flight path
    // angle. Near the ground it must stay below the tail strike limit, and
    // the flare is exactly where the guidance would otherwise ask for the
    // most attitude it can get.
    if (vehicle_.maxLandingPitch > 0.0 && heightAboveRunway <= geometry_.flareEntry) {
      const double pitchAllowance = vehicle_.maxLandingPitch - state.fpa;
      command.aoa = std::min(command.aoa, std::max(pitchAllowance, 0.0));
    }

    // And the load factor, last of all and over every branch above it.
    //
    // aoaForVerticalAccel bounds what IT computes, and its own comment says the
    // bound is applied last so it wins over everything else - but that is only
    // true of the commands that pass through it. Three branches assign the
    // attitude directly and none of them can be reached from inside it: the
    // BACKSIDE floor at :3392, the recovery floor at :3303, and the zero at
    // :3142.
    //
    // Measured 2026-08-29 on the grid worst case: the peak of 3.87 g against a
    // limit of 3.0 was flown with the limiter reading BACKSIDE and the attitude
    // at exactly bestGlideAoa, which that floor had assigned directly. No bound
    // inside aoaForVerticalAccel could see it.
    //
    // A limit that some commands respect is not a limit. This is the one place
    // every branch has already passed through, so it goes here.
    command.aoa = boundToLoadFactor(state, command.aoa);

    // Below a few metres, stop flying and hold the attitude.
    //
    // A vehicle this close to the runway with an acceptable sink rate is going
    // to land. There is nothing left for a vertical loop to achieve and every
    // remaining correction it makes is harmful: the reference has metres to
    // work with, the loop has a second, and the only thing it can do with the
    // authority it has is lift the vehicle off its own approach.
    //
    // That is not a hypothesis. Measured on 2026-08-25, the commanded vertical
    // acceleration stayed POSITIVE through the entire final descent, +4.4 at
    // fifty metres and still +1.8 at twenty, and three hundred metres past the
    // threshold the sink rate went negative and the vehicle climbed away. Every
    // attempt to fix that by changing the reference produced a different route
    // to the same result, because the reference was never the problem: a closed
    // loop with seconds of memory has no business in the last four seconds of a
    // landing.
    //
    // So the angle of attack is latched at the value the approach arrived with
    // and held. The vehicle settles on the attitude it was trimmed at, which is
    // what a pilot does and what the airframe is shaped for.
    //
    // ...and that reasoning is now wrong, because what it was a substitute for
    // exists.
    //
    // Latching the attitude was written when the loop could not hold a sink
    // rate and freezing it was better than letting it thrash. It holds the
    // ANGLE, and the angle is not what has to stay constant: airspeed is still
    // decaying through the last twenty metres, lift goes as its square, and a
    // frozen angle therefore means falling lift and a growing sink exactly when
    // neither can be afforded.
    //
    // Measured on 2026-08-27, with the sink hold from thirty metres working
    // perfectly above it - 1.8 to 1.9 m/s held for eight hundred metres of
    // runway - the attitude froze at 1.26 degrees and the sink went 1.91, 2.46,
    // 3.45, 4.33, 4.84 while the speed fell from 130 to 120. The vehicle
    // touched down at 4.47 m/s having been at 1.9 twenty metres earlier.
    //
    // The loop below thirty metres now holds a sink rate rather than a path,
    // which is the whole of what the last seconds need, and it has to keep
    // working to hold it: as the speed decays the angle must RISE to keep the
    // same lift. That is what a pilot does in the last seconds and it is the
    // opposite of holding still.

    // Speedbrake: the energy surplus is the command. Dynamic pressure is a
    // limit, not a target.
    //
    // TM-104744 section 3.11 puts the Shuttle's speedbrake on dynamic pressure
    // error, and this followed it: a proportional and integral loop chasing the
    // dynamic pressure of the approach, with energy entering as a bias worth
    // one full deployment per corridor of error. That weighting is the defect.
    // The corridor on final is thousands of metres, so a real deficit of a
    // hundred metres was worth three per cent against a dynamic pressure error
    // worth fifteen, and the brake went on destroying energy the vehicle did
    // not have.
    //
    // No weighting fixes that, because it is not a question of weight. The
    // speedbrake can do exactly one thing, destroy energy, so the quantity that
    // decides whether it opens is the energy surplus and nothing else. Dynamic
    // pressure keeps a say only in the direction it is entitled to: it may
    // CLOSE the brake to protect the airspeed, and it may open it to protect
    // the structure, but it may not open it to chase a number.
    // Surplus over the corridor: one corridor of surplus is one full
    // deployment, which is the definition of the corridor.
    // ON THE FINAL STRAIGHT IT IS THE AIRSPEED, NOT THE ENERGY.
    //
    // Pitch holds the glide slope there, so pitch is no longer available to
    // move energy between height and speed. Which leaves the speedbrake as the
    // only thing that can, and the quantity it must answer is the one pitch has
    // stopped answering: how fast the vehicle is going.
    //
    // Driven off the total energy instead, the brake opens for a vehicle whose
    // surplus is entirely height and makes it slower still. Measured on
    // 2026-08-25 on the straight: the vehicle was descending at 24 degrees
    // against a 20 degree reference with the brake at 0.90, and its speed went
    // from 188 to 182 m/s over twenty seconds. It arrived at the flare at 90 to
    // 120 m/s against an approach speed of 180, could not arrest the sink, and
    // touched down between 8 and 20 m/s. The energy was there. It was in the
    // wrong place, and the brake cannot move it, only destroy it.
    //
    // This is the Shuttle's own assignment on the outer glide slope, and it is
    // the ordinary glider one: the path is flown with the nose and the speed is
    // flown with the brake.
    //
    // Normalised by the approach speed so it is a fraction like the energy term
    // it replaces, and so the gains carry over unchanged.
    const double onStraightOrFlare = leg_ == Leg::Prefinal || leg_ == Leg::Flare;
    const double surplus =
        onStraightOrFlare
            ? (geometry_.approachSpeed > 1.0
                   ? (speed - geometry_.approachSpeed) / geometry_.approachSpeed
                   : 0.0)
            : (energyBand > 1.0 ? terminal_.energyError / energyBand : 0.0);

    // The integral works on the same quantity the command does, so it winds up
    // for a surplus and unwinds for a deficit rather than remembering a dynamic
    // pressure the vehicle no longer has.
    speedbrakeIntegral_ =
        std::clamp(speedbrakeIntegral_ + kSpeedbrakeIntegral * surplus * dt, -1.0, 1.0);

    // Back-calculated off the actuator's own stops, which is the anti-windup
    // this loop never had.
    //
    // The integral was advanced unconditionally and the result clamped to [0,1]
    // with nothing told to the integrator, so once the brake was already fully
    // out the integral kept climbing toward its own limit of one and then had to
    // be unwound in real time before the surface could begin to move. The
    // recovery elsewhere only fires on a hard energy ceiling of zero; for any
    // binding ceiling in between, or for a vehicle slow and HIGH, nothing
    // unwound it.
    //
    // Subtracting exactly what the clamp removed leaves the integral holding
    // only what the actuator can actually deliver, so it starts coming back the
    // instant the demand does. No constant appears: the correction is the
    // difference between what was asked for and what was sent.
    const double raw = kSpeedbrakeProportional * surplus + speedbrakeIntegral_;
    command.speedbrake = std::clamp(raw, 0.0, 1.0);
    speedbrakeIntegral_ += command.speedbrake - raw;

    // Overspeed is the one case where dynamic pressure may open the brake on
    // its own: past the structural limit the energy question stops mattering.
    if (state.dynPressure > vehicle_.maxDynPressure && vehicle_.maxDynPressure > 0.0) {
      command.speedbrake = 1.0;
    }

    // A deficit is not something to spend more energy on.
    //
    // The speedbrake exists to throw energy away and it can do nothing else. It
    // cannot make range, it cannot make height, and it cannot make airspeed. So
    // when the vehicle is below its energy reference there is no case in which
    // holding the brake out is the right answer, whatever the dynamic pressure
    // loop believes: being fast and low is recovered by trading the speed for
    // height, not by destroying the speed.
    //
    // Written as a ceiling rather than as another term because it is not a
    // preference to be weighed against the others. Measured on 2026-08-25: with
    // the integral unwinding correctly the command still sat at nought point
    // two five for a minute against a steady deficit of three hundred and fifty
    // metres, because a decaying integral reaches zero slowly and the ground
    // does not wait for it.
    //
    // The deadband is a fraction of the band the scoring already uses, so it
    // scales with the approach rather than being a metre count invented here,
    // and it keeps the ceiling from chattering as the error crosses zero.
    // Tapered, not switched.
    //
    // Written as a threshold this closes the brake the instant the energy error
    // crosses it, and an energy error that sits near the threshold crosses it
    // continuously. Measured on 2026-08-25: the error hovered between minus
    // eighteen and minus twenty-six metres against a threshold in that range,
    // and the airbrake changed position eighty-six times in one approach, once
    // a second for the last quarter of it. A hard limit on a quantity that
    // dithers is a relay, and this vehicle's airbrake is a three-position
    // mechanism that has to move to obey it.
    //
    // A ramp has no such edge: the ceiling falls from full to nothing across a
    // band of energy error, so a dithering error moves the ceiling by the
    // amount it dithers rather than between the extremes. The band is a tenth
    // of the corridor the scoring already uses, which is wide enough to cover
    // the dither and narrow enough that a real deficit still stows the brake
    // promptly.
    // The width of the taper is what the brake itself can spend in half a
    // second, which makes it a physical quantity rather than a chosen one.
    //
    // A tenth of the energy corridor was tried and is far too wide: at fifteen
    // kilometres it came out at three hundred and fifty metres, so a deficit of
    // a hundred metres closed the brake by only a quarter and the vehicle went
    // on braking while short. The corridor is a statement about the whole
    // approach; the question here is much smaller, and it is how much energy
    // this brake destroys while it is open.
    //
    //   dE/dt = q A_brake V / (m g)   [metres of energy height per second]
    //
    // Closing the ceiling over half a second of that means the brake is shut by
    // the time the deficit reaches what it would itself have created, which is
    // the only deficit it can be blamed for. For this glider on final that is
    // about forty metres.
    if (terminal_.energyError < 0.0 && state.mass > 0.0) {
      const double spendRate = state.dynPressure * vehicle_.speedbrakeDragArea * speed /
                               std::max(state.mass * g0, 1.0);
      const double closeBand = std::max(0.5 * spendRate, 1.0);
      const double ceiling = std::clamp(1.0 + terminal_.energyError / closeBand, 0.0, 1.0);
      command.speedbrake = std::min(command.speedbrake, ceiling);
      if (ceiling <= 0.0) speedbrakeIntegral_ = std::min(speedbrakeIntegral_, 0.0);
    }
    command.gearDown = heightAboveRunway <= vehicle_.gearDownAltitude;
  }

  // Rollout. From touchdown the vehicle is a vehicle on a road.
  //
  // The flag matters as much as the brake level: it tells the effector layer to
  // stop flying. Wings that are no longer carrying the weight do not want
  // aileron, and an elevator still trying to hold a flight path will either
  // lift the nose off the runway or press the gear into it. What is still worth
  // having is the brakes, because the vehicle has to stop. The rudder is silent
  // for now - see the ground branch in the adapter - and the rollout tracks the
  // centreline without it.
  //
  // Brakes at the documented speed and not before, and from the RIGHT paragraph
  // of the manual. This block used to cite "once below 150 m/s", which the
  // Orbiter User Manual gives for a runway circuit that never left the
  // atmosphere. For a vehicle returning from orbit the same manual says "Deploy
  // airbrakes fully. Use wheel brakes at ground speed < 100 m/s", and the
  // profile key wheel_brake_speed carries that hundred. The number below the
  // wrong one was 150, and touchdown_speed is also 150, so full braking went on
  // at the first sample of the rollout and the vehicle left the runway.
  //
  // Above the threshold the wings still carry part of the weight, so the wheels
  // carry less of it and braking there is mostly tyre wear - and, as measured,
  // a skid. The speedbrake is out for the whole rollout for the reason it is out
  // on a real one: it works while the wheel brakes cannot.
  if (leg_ == Leg::Rollout || leg_ == Leg::Stopped) {
    command.rolling = true;
    command.speedbrake = 1.0;
    command.gearDown = true;
    // Brakes at the speed the manual gives for a vehicle coming back from
    // orbit, which is not the speed it gives for a runway circuit.
    //
    // "Deploy airbrakes fully. Use wheel brakes at ground speed < 100 m/s" -
    // Orbiter User Manual, the DeltaGlider reentry walkthrough. Elsewhere, for
    // a local flight that never left the atmosphere, it says 150. The old code
    // took its threshold from touchdown_speed, which is 150, so full braking
    // went on at the first sample of the rollout: the vehicle arrives at about
    // 140 and 140 is under 150.
    //
    // Measured with that in force, and with every surface and every jet already
    // at zero: 7.2 m/s lost in half a second - 1.5 g - then sideslip building
    // 0.4, 2.3, 4.0, 5.9 degrees, 36 degrees of bank, and the vehicle back off
    // the ground at t+1.8. Nothing was commanding it. Sliding on locked wheels
    // there is no cornering force from the tyres and the smallest asymmetry
    // runs away.
    //
    // With them off entirely the speedbrake alone stopped the vehicle in 2270 m
    // of a 5131 m runway, so waiting until 100 m/s costs nothing that matters.
    command.wheelBrake =
        state.groundSpeed <= geometry_.wheelBrakeSpeed ? 1.0 : 0.0;
  }

  // Kept for the airspeed floor next cycle. One guidance cycle of lag against a
  // controller whose natural period is over a minute, and at the profile's bank
  // rate the bank cannot have moved more than a couple of degrees.
  lastBank_ = command.bank;
  lastAoa_ = command.aoa;
  lastBrake_ = command.speedbrake;
  desiredHeadingLast_ = diagnostics_.desiredHeading;

  diagnostics_.reference = href;
  diagnostics_.actual = heightAboveRunway;
  diagnostics_.error = terminal_.altitudeError;
  diagnostics_.altitudeError = terminal_.altitudeError;
  diagnostics_.lateralError = frame.y;
  diagnostics_.energyMargin = terminal_.energyError;
  diagnostics_.onHac = leg_ == Leg::HacTurn || leg_ == Leg::Acquire;
  diagnostics_.captured = captured_;
  diagnostics_.sTurning = leg_ == Leg::STurn;
  // Radius of a coordinated turn at the bank being held: V^2 / (g tan phi).
  // Published rather than left for the display to reconstruct, because the
  // display does not know the bank limit fraction the leg is using.
  diagnostics_.sTurnRadius = 0.0;
  diagnostics_.sTurnSide = 0;
  if (leg_ == Leg::STurn) {
    const double phi = std::fabs(command.bank);
    const double t = std::tan(phi);
    if (t > 1e-3) {
      diagnostics_.sTurnRadius = speed * speed / (g0 * t);
      diagnostics_.sTurnSide = command.bank >= 0.0 ? 1 : -1;
    }
  }
  // The centre's coordinate in the runway frame, which is negative: the circle
  // sits BEFORE the threshold by the length of the final straight.
  //
  // This used to publish rolloutRadius() + finalDistance, a sum of two lengths
  // with the wrong sign that is not a coordinate of anything. Every consumer
  // read it as one. It put the circle on the far side of the threshold in the
  // plan view, and it misled the analysis of the flight of 2026-08-25 into
  // reporting a centre offset of 18 km where the geometry the guidance was
  // actually flying had it at minus 12.
  diagnostics_.hacCentreX = -geometry_.finalDistance;
  diagnostics_.hacCentreY = hacSide_ * rolloutRadius();
  diagnostics_.hacRadius = turnRadius;
  diagnostics_.hacRolloutRadius = rolloutRadius();
  diagnostics_.hacRadiusGain = geometry_.hacRadiusGain;
  diagnostics_.hacSide = hacSide_;
  diagnostics_.vehicleX = frame.x;
  diagnostics_.vehicleY = frame.y;
  diagnostics_.vehicleHeading = frame.headingError;
  diagnostics_.predictedRange = predicted;
  diagnostics_.finalDistance = geometry_.finalDistance;
  diagnostics_.turnAngle = turnAngle;
  // What is being regulated, not which leg is flying. Those are two different
  // statements and the leg already has its own line on the display: putting the
  // leg name here made the panel read "REGULATING ACQUIRE" over a wanted and an
  // actual that were altitudes in metres, so the one row that says what the
  // numbers below it MEAN was saying something else entirely.
  //
  // The vertical channel regulates height above the runway in every leg. The
  // flare regulates the sink rate on the arc, which is the same channel closed
  // on its rate rather than its value, and it is worth naming separately
  // because the numbers underneath change meaning with it.
  // ALTITUDE, always, and the sink rate beside it rather than instead of it.
  //
  // This used to publish the sink rate error under the same name once the flare
  // began, so the one number a pilot reads to know where the vehicle is
  // silently became a different number in the last eight hundred metres. On
  // 2026-08-26 it read positive - "sinking a little slower than asked" - while
  // the vehicle sat thirty metres UNDER its own glide slope and stayed there to
  // the ground. Anyone reading it would conclude the vehicle was high.
  //
  // A display that changes what a field means, at the moment the field matters
  // most, is worse than one that shows nothing.
  diagnostics_.regulatedQuantity = "ALTITUDE";
  diagnostics_.altitudeRate = hdot;
  diagnostics_.verticalIntegral = verticalIntegral_;
  return command;
}

bool TaemTerminal::finished(const VehicleState &state) const {
  (void)state;
  return stopped_;
}

}  // namespace terminal
}  // namespace deorb

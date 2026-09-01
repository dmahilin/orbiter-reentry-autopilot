#include "deorb/adapter/Effectors.h"

#include <windows.h>

#include <algorithm>
#include <cmath>

#include "Orbitersdk.h"
#include "deorb/core/nav/Nav.h"

namespace deorb {
namespace adapter {

namespace {

// Three position airbrake on the stock DeltaGlider: retracted, half, full, one
// notch per keypress. AerodynSubsys drives it that way and there is no API to
// set a position, so a continuous demand has to be rounded to a notch.
constexpr int kSpeedbrakeNotches = 2;

// Below this there is no aerodynamic authority worth splitting and the jets do
// all the work. It is not a threshold to tune: the blend below is continuous
// and this only stops a division by a vanishing dynamic pressure.
constexpr double kMinDynPressure = 1.0;  // [Pa]

double clampUnit(double v) { return std::clamp(v, -1.0, 1.0); }

}  // namespace
namespace {

constexpr double kPi = 3.14159265358979323846;

// The error at which the controller is willing to spend everything it has.
//
// This is the one deliberate choice in the attitude loop, and it is stated here
// rather than buried in a gain. Fifteen degrees: past that the vehicle is
// manoeuvring and the rate limit governs, so there is nothing to gain from
// holding authority back.
constexpr double kSaturationError = 15.0 * kPi / 180.0;

// The natural frequency an axis carries, from its own authority and that error.
//
// The first version derived this from the largest error an attitude loop can be
// given, a full reversal of pi radians, so that a reversal exactly used up the
// authority. That is the wrong end of the problem, and it made the loop useless
// at the errors that actually matter: a second order law demands w_n squared
// times the error, so sizing w_n against pi radians means three degrees of
// error asks for one and a half per cent of the available torque.
//
// The consequence was measured. On entry the angle of attack crept from the
// commanded fifty degrees down towards nothing while the elevator sat at a
// quarter of its travel and the jets at the same fraction, neither of them
// anywhere near their limits, because nothing was asking them for more. The
// aerodynamic moment that was pushing the nose down did not need to be large;
// it only had to be larger than what a loop sized for a reversal would answer
// with.
//
// Sized against the error we are willing to saturate at instead, and large
// errors are handled by the rate limit, which is what it is for.
double scaleFor(double saturationError) {
  return saturationError > 0.0 ? saturationError : kSaturationError;
}

// The bandwidth a 0.1 s step can carry, expressed as wn*dt.
//
// A continuous design says nothing about the rate it is sampled at, and this
// loop derives its frequency from the authority available - so in thick air at
// landing speed the authority is large, the frequency follows it up, and
// nothing in the formula notices that the step is fixed. Past a point the
// discrete loop stops behaving like the continuous one it was designed as and
// starts oscillating at a period of a few steps.
//
// Measured on the rollout of 2026-08-27: the yaw error alternated sign and grew
// 0.19, 0.68, 1.75, 4.11, 6.30, 7.81 degrees with a period near a second, which
// is about 6.3 rad/s against a 0.1 s step - wn*dt near 0.63. The rudder reached
// full travel at t+1.4 and from there the loop was a relay.
//
// 0.3 keeps about twenty samples in a natural period, which is the usual floor
// for a sampled second order loop to still resemble its continuous design. It
// is a sampling constraint, not a tuning gain: dt is known at runtime and the
// bound falls out of it. CANDIDATE only in the sense that the exact number has
// not been swept; the structure is not a guess.
constexpr double kBandwidthTimesStep = 0.3;

double naturalFrequency(double accel, double saturationError, double dt) {
  const double scale = saturationError > 0.0 ? saturationError : kSaturationError;
  double wn = accel > 0.0 ? std::sqrt(accel / scale) : 0.0;
  if (dt > 0.0) wn = std::min(wn, kBandwidthTimesStep / dt);
  return wn;
}

}  // namespace


double Effectors::axisDemand(double error, double rate, double accel, double dt,
                             AxisIntegral &integral, double saturationError,
                             bool clearOnLargeError) {
  if (accel <= 0.0 || dt <= 0.0) return 0.0;

  // Proportional and derivative, with the rate it asks for limited to the rate
  // it could still stop from.
  //
  // Both of the laws this replaces failed, and in opposite directions.
  //
  // Plain proportional and derivative overshot. A hundred and eighty degrees of
  // error asks for more angular acceleration than the vehicle has, so the
  // command saturates; while saturated the derivative term shapes nothing, the
  // rate keeps building, and the vehicle arrives turning too fast to stop.
  // Measured on the slew into the entry attitude: error down to twenty three
  // degrees, back out to fifty eight, angle of attack sailing from a commanded
  // fifty through to sixty one.
  //
  // The stopping parabola on its own chattered. Its slope is infinite at the
  // origin, so an error of a thousandth of a degree still demands a rate a
  // thousand times out of proportion to it; the vehicle takes that rate, passes
  // through zero, the sign flips, and the jets slam the other way every step.
  //
  // What works is the first law with the second used only as a ceiling. Near
  // zero the rate demand is proportional to the error, which is smooth and has
  // a finite slope, so there is nothing to chatter about. Far from zero it is
  // capped at the square root of twice the acceleration times the error, which
  // is the fastest the vehicle could be going and still stop on target, so
  // saturation can no longer build a rate that has to be overshot to shed.
  //
  // The cap is drawn at half the available acceleration. The other half is what
  // makes it catchable: a limit drawn at full authority can only be followed
  // exactly, and a controller stepping in discrete time never follows anything
  // exactly.
  const double wn = naturalFrequency(accel, saturationError, dt);
  if (wn <= 0.0) return 0.0;

  const double stoppable = std::sqrt(2.0 * (0.5 * accel) * std::fabs(error));
  double wanted = 0.5 * wn * error;
  if (std::fabs(wanted) > stoppable) wanted = error >= 0.0 ? stoppable : -stoppable;

  // The integral stands on the RATE error, not on the attitude error.
  //
  // On the attitude error it cannot tell two situations apart. During a slew the
  // error is large and shrinking and there is nothing to integrate; held against
  // a steady moment the error is large and staying, and integrating is the only
  // thing that will move it. Both look the same to a gate on the error, and
  // every gate tried here failed one case to fix the other: left open it wound
  // up over a two radian slew and reversed the vehicle, closed it left the
  // glider at three degrees of angle of attack against a commanded fifty, with
  // the elevator sitting at a quarter of its travel because nothing was asking
  // for more.
  //
  // On the rate error the two separate themselves. In a slew the vehicle is
  // already turning at the rate the law asked for, the rate error is near zero,
  // and nothing accumulates. Held against a moment the vehicle is not turning
  // at all while the law asks for a rate, the rate error persists, and the
  // integral grows until the demand is enough to overcome whatever is pushing
  // back. No gate, no threshold, and nothing to tune.
  // Integral gain sized against the manoeuvre, not against the loop.
  //
  // The measurement that forced it, 2026-08-25: a standing pointing error of 1.3
  // degrees held unchanged for the whole flare arc with the elevator at 0.28 of
  // its travel. The commanded angle of attack was 2.9 degrees, the vehicle flew
  // 1.7, and that missing 1.2 degrees is the entire flare. The integral was
  // still climbing when the manoeuvre it existed to hold had ended.
  //
  // The arithmetic in this paragraph used to be written for an integral standing
  // on the RATE error, with a coefficient of wn over three reaching parity with
  // the proportional term after three over wn seconds. Both halves have since
  // moved: the integral stands on the ANGLE - see the block below, which is the
  // one that governs - and the coefficient is wn cubed, which is what an angle
  // integral needs to produce an acceleration. Parity now arrives in about one
  // over wn, inside the manoeuvre rather than after it.
  const double rateError = wanted - rate;

  // The integral stands on the ATTITUDE error, not on the rate error.
  //
  // It used to stand on the rate error, on the reasoning that the rate is what
  // the loop commands. That is true and it is the wrong quantity, because the
  // state this loop actually settles into has a standing ATTITUDE error and
  // almost no rate error at all.
  //
  // Measured on the final approach of 2026-08-26. The guidance asked for 0.39
  // degrees of angle of attack and the vehicle held minus 0.02, steady, for the
  // whole approach. In that state the loop's commanded moment was exactly
  // balancing the airframe's own restoring moment - equilibrium, with the
  // elevator at eight per cent of its travel and the jets idle. The rate error
  // there was 0.0169 rad/s against a wanted rate almost the same size, so the
  // integral crept from 0.0010 to 0.0025 over a hundred seconds when it needed
  // about two tenths. It could not remove the error because the quantity it was
  // watching had already gone quiet while the job was still undone.
  //
  // Four tenths of a degree does not sound like much. At that dynamic pressure
  // it is the entire correction: the vertical channel was asking for 6.3 m/s^2
  // of upward acceleration to close a thirty metre gap, and 0.4 degrees is what
  // 6.3 m/s^2 costs. So the whole of the standing thirty metre offset under the
  // glide slope, and the 458 m short touchdown that came of it, is this line.
  //
  // The gain follows from the units. An integral on an angle accumulates
  // angle-seconds, so it needs wn^3 to come back as an angular acceleration,
  // and wn^3 is also what makes it reach parity with the proportional term in
  // one over wn - the same period everything else in this loop is sized on.
  double demand = 2.0 * wn * rateError + wn * wn * wn * integral.value;

  // Frozen at saturation and nowhere else: past the stops more integral buys
  // nothing and costs the overshoot it takes to unwind. Unwinding is allowed
  // even while saturated, which is why the sign test is there.
  //
  // And only inside the linear band, because an integral is for the residue a
  // proportional term leaves, not for driving a manoeuvre.
  //
  // Standing on the angle it winds up through a large slew: a hundred and
  // eighty degree reversal spends tens of seconds far from the target with the
  // error at full size, and saturation does not stop it because the rate demand
  // is capped by the stopping parabola, so the command sits BELOW the available
  // acceleration for most of the turn. The integral arrives at the target
  // carrying everything it collected on the way and drives the vehicle straight
  // past it.
  //
  // Reported from the cockpit on 2026-08-27: worse at settling on a commanded
  // attitude in vacuum than before this change, and the same in the atmosphere
  // before the alignment turns - the two places where the commands are large.
  //
  // The band is the same saturation error the loop is sized against, so it
  // needs no constant of its own: inside it the law is linear and an integral
  // belongs; outside it the vehicle is slewing and the integral has no business
  // there. Cleared rather than frozen, so a manoeuvre does not deliver a stale
  // integral to the attitude it ends on.
  if (std::fabs(error) > scaleFor(saturationError)) {
    // Cleared only where a large error means the command moved. Where it means
    // the vehicle is losing, the integral is the one term still fighting and is
    // frozen instead - see Command::attitudeErrorIsSlew for the measurements
    // that separate the two.
    if (clearOnLargeError) {
      integral.value = 0.0;
    } else if (integral.value * error < 0.0) {
      // UNWINDING is allowed out here, growing is not. Same escape the
      // saturation freeze below already has, and for the same reason: a frozen
      // integral that happens to OPPOSE the error is not the memory of a moment
      // the vehicle is losing against, it is a latch.
      //
      // Measured on the entry of 2026-08-31, the flight that handed over 1720 km
      // short of the runway. From Mach 6.7 to handover the guidance commanded
      // wings level and the vehicle held 41.2 degrees of bank for ten minutes,
      // flat: bank_err -41.18 deg median over 4563 samples, r_dem -0.0002
      // rad/s^2, aileron -0.001, the jets idle. At 4372 Pa the axis had 0.5035
      // rad/s^2 available and wn was 1.387 rad/s, so the proportional term alone
      // was asking for -1.366 rad/s^2. Only the integral can cancel that, and
      // the value that cancels it exactly is +0.512 rad s.
      //
      // The lock is what makes it permanent rather than a transient. Outside the
      // band the integral neither updates nor clears, and the error can only
      // come back inside the band if the loop moves the vehicle - which it will
      // not do while the frozen integral is cancelling the term that would move
      // it. Holding 41 degrees of bank throws away a quarter of the vertical
      // lift; the vehicle sank, the drag sat at 2.6 m/s^2 against a reference of
      // 1.5, the range control saturated at its floor with 1417 km still to fly,
      // and the entry ran out. That is what a latch on this axis costs.
      //
      // The product of the two signs is the whole test. The proportional term
      // carries the sign of the error, so an integral of the OPPOSITE sign is
      // subtracting from the correction - that is the latch, and the product is
      // negative there. Adding error * dt then walks the integral towards zero
      // and cannot walk it past, because the instant it crosses, the signs agree
      // and this branch stops firing. Signs already agreeing means the integral
      // is pulling the way the error wants and is doing the job it exists for,
      // so it stays frozen and is not allowed to grow out here.
      integral.value += error * dt;
    }
  } else if (std::fabs(demand) < accel || (demand > 0.0) != (error > 0.0)) {
    integral.value += error * dt;
  }

  // NOT bounded by a share of the axis authority. That was tried and it was
  // wrong, and the measurement that killed it is worth keeping.
  //
  // The reasoning was that an integral exists to cancel a steady moment, not to
  // fly the vehicle, so it must not take the authority the rest of the loop
  // needs to respond with - and half was written down as a decision rather than
  // a derivation, which it was. What it missed is that holding forty degrees of
  // angle of attack against the airflow IS cancelling a steady moment, and that
  // moment is most of what the axis can produce.
  //
  // Measured on two flights of the same vehicle through the same entry, one
  // before the cap and one after:
  //
  //                          integral term, as a share of axis authority
  //                             maximum    mean     held 40 deg
  //   uncapped                     91%      73%          100% of samples
  //   capped at half               50%      35%           30%
  //
  // With the cap the elevator sat on its stop, the demand asked for 0.74 rad/s2
  // against 0.295 available, and the angle of attack slid from 40 degrees to 17
  // as the dynamic pressure built - which at Mach 21 is not a control problem,
  // it is the thermal protection turning away from the flow. The project owner
  // called it from the cockpit before the telemetry was read: something is
  // interfering in the control loops.
  //
  // What DOES bound the integral is the band above: it collects only inside the
  // linear region and is cleared outside it, so it cannot wind through a slew.
  //
  // Back-calculation anti-windup was added here on 2026-08-28 and REMOVED the
  // same night, because it was flown and it was a disaster. Kept as a warning,
  // because the argument for it is a good one and somebody will make it again.
  //
  // The observation was real: measured over two 400 km entries, the pitch
  // integral alone reached 2.7 and 3.6 times the acceleration the axis can
  // produce. The reasoning was standard: whatever the demand loses to the stops
  // should be taken back out of the integral, and this file already does exactly
  // that for the speedbrake.
  //
  // What was written was
  //
  //     if (delivered != demand) integral.value += (delivered - demand) / wn^3;
  //
  // and wn^3 is about a thousandth, so that removes the WHOLE excess in one
  // step. It is a deadbeat correction - the same fault as a gain of 1/dt in
  // another costume - and it turned a bounded integral into a violently
  // oscillating one.
  //
  // Flown on the 400 km deorbit immediately afterwards, against the flight two
  // hours earlier that differed in nothing else:
  //
  //     integral over authority, in air     0.92 peak  ->  27.53 peak
  //     angle of attack error above 35 deg  -0.01 mean ->  -13.01 mean
  //                                         -0.74 worst -> -219.99 worst
  //     the entry                           flew        ->  fell out of the sky,
  //                                         79 km to 1.3 km in 156 seconds
  //
  // Two lessons, and the second is the important one. Back-calculation needs its
  // own tracking time constant; dividing by the integral gain is not a slower
  // version of the right answer, it is a different and unstable law. And the
  // problem it was aimed at was not the emergency it looked like: 2.7 and 3.6
  // were VACUUM figures, where clearOnLargeError already deals with the slew,
  // and in the air the integral never passed 0.92 of authority on a flight that
  // landed 2 m off the centreline.
  return demand;
}

void Effectors::holdAttitude(VESSEL *vessel, const VehicleProfile &profile,
                             const VehicleState &state, const Command &command, double dt) {
  // The rotation still wanted, from a quaternion, on all three axes at once.
  //
  // Not Euler angles. A pitch and a bank are two numbers describing a rotation
  // that takes three, so the third has to come from a convention about the
  // order they are applied in, and any two pieces of code that disagree about
  // that convention will disagree about the attitude while both believing they
  // agree. Worse, near ninety degrees of pitch the two remaining angles stop
  // being independent and the error stops meaning anything. A quaternion has
  // none of that: it is the rotation, once, without a sequence.
  const double cl = std::cos(state.lat), sl = std::sin(state.lat);
  const double co = std::cos(state.lon), so = std::sin(state.lon);
  const Vec3 vertical{cl * co, cl * so, sl};
  const Vec3 east{-so, co, 0.0};
  const Vec3 north = cross(vertical, east);

  // Orbiter's local horizon frame is x east, y up, z north, stated on
  // HorizonRot in VesselAPI.h. HorizonInvRot then takes it into the body.
  VECTOR3 wantNose{0.0, 0.0, 0.0};
  VECTOR3 wantUp{0.0, 0.0, 0.0};
  vessel->HorizonInvRot(_V(dot(command.attitudeNose, east), dot(command.attitudeNose, vertical),
                           dot(command.attitudeNose, north)),
                        wantNose);
  vessel->HorizonInvRot(_V(dot(command.attitudeUp, east), dot(command.attitudeUp, vertical),
                           dot(command.attitudeUp, north)),
                        wantUp);

  const double noseLength = std::sqrt(dotp(wantNose, wantNose));
  if (noseLength < 1e-9) return;
  wantNose = wantNose / noseLength;

  // Orthogonalise rather than trust. The pair arrives perpendicular by
  // construction, but two rotations and a normalisation later a fraction of a
  // degree of skew is enough to make the matrix below not quite a rotation, and
  // the quaternion extracted from a not quite rotation is quietly wrong.
  wantUp = wantUp - wantNose * dotp(wantUp, wantNose);
  const double upLength = std::sqrt(dotp(wantUp, wantUp));
  if (upLength < 1e-9) return;
  wantUp = wantUp / upLength;

  const VECTOR3 wantRight = _V(wantUp.y * wantNose.z - wantUp.z * wantNose.y,
                               wantUp.z * wantNose.x - wantUp.x * wantNose.z,
                               wantUp.x * wantNose.y - wantUp.y * wantNose.x);

  // Columns are where the body axes have to go, so this is the rotation the
  // vehicle still owes, expressed in its own frame.
  const double m00 = wantRight.x, m01 = wantUp.x, m02 = wantNose.x;
  const double m10 = wantRight.y, m11 = wantUp.y, m12 = wantNose.y;
  const double m20 = wantRight.z, m21 = wantUp.z, m22 = wantNose.z;

  double qw = 0.0, qx = 0.0, qy = 0.0, qz = 0.0;
  const double trace = m00 + m11 + m22;
  if (trace > 0.0) {
    const double s = std::sqrt(trace + 1.0) * 2.0;
    qw = 0.25 * s;
    qx = (m21 - m12) / s;
    qy = (m02 - m20) / s;
    qz = (m10 - m01) / s;
  } else if (m00 > m11 && m00 > m22) {
    const double s = std::sqrt(1.0 + m00 - m11 - m22) * 2.0;
    qw = (m21 - m12) / s;
    qx = 0.25 * s;
    qy = (m01 + m10) / s;
    qz = (m02 + m20) / s;
  } else if (m11 > m22) {
    const double s = std::sqrt(1.0 + m11 - m00 - m22) * 2.0;
    qw = (m02 - m20) / s;
    qx = (m01 + m10) / s;
    qy = 0.25 * s;
    qz = (m12 + m21) / s;
  } else {
    const double s = std::sqrt(1.0 + m22 - m00 - m11) * 2.0;
    qw = (m10 - m01) / s;
    qx = (m02 + m20) / s;
    qy = (m12 + m21) / s;
    qz = 0.25 * s;
  }

  // A quaternion and its negative are the same rotation but not the same path:
  // one goes the short way round and the other the long way. Taking the one
  // with a positive scalar part always turns through less than half a turn.
  if (qw < 0.0) {
    qw = -qw;
    qx = -qx;
    qy = -qy;
    qz = -qz;
  }

  const double sine = std::sqrt(qx * qx + qy * qy + qz * qz);
  const double angle = 2.0 * std::atan2(sine, qw);

  // Negated for Orbiter's vessel frame, which is left handed. Measured, not
  // deduced: the RcsCheck run of 2026-08-25 commanded level +1 on axis 0 and
  // read back a positive wx, while the group Orbiter fires for it is the one
  // whose nose jet pushes +y, that is, the one that rotates +z towards +y. In
  // the right handed algebra above that rotation is about minus x.
  //
  // Taken unnegated the loop drove the vehicle away from the demand: pointing
  // error grew from sixty nine degrees to a hundred and seventy eight and
  // stopped there only because that is as wrong as an angle can be. The rate
  // terms below are NOT negated; those come from GetAngularVel already in
  // Orbiter's convention.
  const double scale = sine > 1e-12 ? -angle / sine : 0.0;
  const double errorPitch = qx * scale;
  const double errorYaw = qy * scale;
  const double errorRoll = qz * scale;

  const double mass = vessel->GetMass();
  VECTOR3 pmi{0.0, 0.0, 0.0};
  vessel->GetPMI(pmi);
  VECTOR3 avel{0.0, 0.0, 0.0};
  vessel->GetAngularVel(avel);
  const double q = std::max(vessel->GetDynPressure(), 0.0);

  const double inertiaPitch = mass * std::max(pmi.x, 1e-6);
  const double inertiaYaw = mass * std::max(pmi.y, 1e-6);
  const double inertiaRoll = mass * std::max(pmi.z, 1e-6);

  // What each axis can produce right now, surfaces and jets together. The
  // authority sets the loop bandwidth, so a loop that runs on jets in vacuum
  // and on surfaces at entry speeds gets faster as the air arrives without
  // anything being scheduled by hand.
  // Signed effectiveness, because one of these surfaces works backwards.
  //
  // Measured on the entry run of 2026-08-25: a positive rudder deflection yaws
  // the glider the opposite way to a positive command on the yaw jets. The
  // adapter was handing both the same number and they cancelled each other in
  // part; where the rudder is the stronger of the two the vehicle went the way
  // the rudder said. Nothing here assumes a direction any more: the profile
  // carries the sign, the magnitude is the authority, and the sign only decides
  // which way the surface is pushed.
  const double pitchPerPa = profile.elevatorPitchTorquePerPa;
  const double yawPerPa = profile.rudderYawTorquePerPa;
  const double rollPerPa = profile.aileronRollTorquePerPa;

  const double aeroPitch = std::fabs(pitchPerPa) * q;
  const double aeroYaw = std::fabs(yawPerPa) * q;
  const double aeroRoll = std::fabs(rollPerPa) * q;

  const double pitchSense = pitchPerPa < 0.0 ? -1.0 : 1.0;
  const double yawSense = yawPerPa < 0.0 ? -1.0 : 1.0;
  const double rollSense = rollPerPa < 0.0 ? -1.0 : 1.0;

  const double pitchAccel = (aeroPitch + std::max(profile.rcsPitchTorque, 0.0)) / inertiaPitch;
  const double yawAccel = (aeroYaw + std::max(profile.rcsYawTorque, 0.0)) / inertiaYaw;
  const double rollAccel = (aeroRoll + std::max(profile.rcsRollTorque, 0.0)) / inertiaRoll;

  // Full three term control on every axis. The integral is not optional in the
  // atmosphere: hold a command away from trim and the air answers with a
  // constant moment for as long as it is held, and proportional and derivative
  // terms alone settle at a constant error against a constant moment. In vacuum
  // it earns its place too, because retrograde turns with the orbit and a
  // steadily moving target leaves a constant lag for the same reason.
  // Inside the pointing tolerance the burn asks for nothing.
  //
  // command.thrustAxisTolerance has been published by the burn since it was
  // written and read by nobody. This is the other half of a mechanism built from
  // both ends and never joined in the middle: a withinDeadband helper existed
  // for exactly this and was removed earlier today as dead code, which it was,
  // because nothing had ever called it.
  //
  // Why it is worth having is on the field itself: a pointing error costs the
  // burn a factor of cos of itself, and the tolerance is the angle whose cosine
  // loss equals the tolerance the burn search already converged to. Below it the
  // jets spend propellant to improve a number inside the noise of the thing it
  // feeds - during a burn, out of the tank the burn is drawing from.
  //
  // Both halves, angle AND rate. An angle-only deadband is a relay: it lets the
  // vehicle drift to the edge carrying rate, then commands a correction that
  // takes it to the other edge. The rate half is the rate at which the loop
  // would be asking for exactly the deadband's worth of correction, so the two
  // are one statement rather than two choices.
  //
  // NOT YET FLOWN. It can only act while thrustAxisTolerance is non-zero, which
  // is during the deorbit burn, and that needs a flight from orbit rather than
  // the forty kilometre scenario every test today has used.
  // Only while the engine is actually burning, which is the only time the
  // tolerance is an argument about anything.
  //
  // The field's own justification is that a pointing error costs the BURN a
  // factor of cos of itself, so below the tolerance the jets are spending
  // propellant to improve a number already inside the noise of the thing it
  // feeds. That argument has no force while the vehicle is merely waiting for
  // ignition: there is no burn to protect, and all the deadband buys there is
  // wander.
  //
  // And wander is what it bought. Reported from the cockpit on the first flight
  // that ever exercised it, and measured: through the pre-burn hold the yaw
  // error swung between -2.9 and +2.8 degrees with a period near twenty seconds,
  // the jets firing 9 per cent of the time to push it back each way. That is a
  // deadband limit cycle, and the rate half that was supposed to prevent it was
  // useless: wn is sqrt(0.17/0.0447) = 1.95 rad/s, so wn * tolerance allows five
  // degrees a second and the vehicle can sail straight through the whole
  // deadband while the test calls it quiet.
  //
  // Gating on the throttle rather than tightening the rate half, because the
  // rate half was never the point. The tolerance describes what the burn can
  // afford, so it applies while the burn is happening.
  const double pointing = command.throttle > 0.0 ? command.thrustAxisTolerance : 0.0;
  const auto quiet = [&](double error, double rate, double accel) {
    if (pointing <= 0.0) return false;
    const double wn = naturalFrequency(accel, pointing, dt);
    return std::fabs(error) <= pointing && std::fabs(rate) <= wn * pointing;
  };

  const double demandPitch =
      quiet(errorPitch, avel.x, pitchAccel)
          ? 0.0
          : inertiaPitch * axisDemand(errorPitch, avel.x, pitchAccel, dt, pitchIntegral_,
                                      command.attitudeSaturationError,
                                      command.attitudeErrorIsSlew);
  const double demandYaw =
      quiet(errorYaw, avel.y, yawAccel)
          ? 0.0
          : inertiaYaw * axisDemand(errorYaw, avel.y, yawAccel, dt, yawIntegral_,
                                    command.attitudeSaturationError,
                                    command.attitudeErrorIsSlew);
  const double demandRoll =
      quiet(errorRoll, avel.z, rollAccel)
          ? 0.0
          : inertiaRoll * axisDemand(errorRoll, avel.z, rollAccel, dt, rollIntegral_,
                                     command.attitudeSaturationError,
                                     command.attitudeErrorIsSlew);

  // The surfaces take over from the jets as the air arrives, and the jets go
  // quiet by themselves.
  //
  // Two schemes were tried before this one and each failed at one end.
  //
  // Surfaces first and jets for the remainder put the control surfaces on their
  // stops in vacuum: Orbiter reports a few billionths of a pascal at two hundred
  // kilometres rather than a clean zero, so the elevator's authority was not
  // zero, merely absurdly small, and a demanded torque divided by an absurdly
  // small authority is full travel every time.
  //
  // Equal fractions of each effector's own authority fixed that but never
  // retired the jets: at any dynamic pressure they kept firing at whatever
  // fraction the surfaces were using, spending propellant on control the air was
  // already providing.
  //
  // What works is to weight the surface by its SHARE of the total authority.
  // The share goes to zero as the air thins, so the surface stays put in vacuum;
  // it goes to one as the air thickens, so the surface takes the whole demand;
  // and the jets are given only what is left over, which at that point is
  // nothing. No handover altitude, no threshold, and both limits fall out of the
  // same expression.
  // Surfaces take everything they can; the jets get only what is left.
  //
  // The scheme before this one weighted each surface by its share of the total
  // authority and gave the jets the remainder, which reads sensibly and is
  // algebraically identical to giving both the same fraction:
  //
  //   surface = share * D / aero = D / (aero + rcs)
  //   jets    = (D - surface * aero) / rcs = D / (aero + rcs)
  //
  // The share cancels. That is why the recordings show the elevator and the
  // pitch jets carrying the same number to four decimal places at seven
  // thousand pascals, where the surfaces could have done all of it alone, and
  // why the jets never retired however thick the air got.
  //
  // A surface is only asked for nothing when it can produce nothing. Below a
  // fiftieth of the jets' authority it is not an effector yet, merely a lever
  // connected to almost no air, and dividing a demanded torque by almost no
  // authority is what put the control surfaces on their stops in vacuum. Above
  // that it leads and the jets fill in.
  constexpr double kSurfaceUseful = 0.02;
  const double elevator = aeroPitch > kSurfaceUseful * std::max(profile.rcsPitchTorque, 1.0)
                              ? clampUnit(demandPitch / aeroPitch) * pitchSense
                              : 0.0;
  const double rudder = aeroYaw > kSurfaceUseful * std::max(profile.rcsYawTorque, 1.0)
                            ? clampUnit(demandYaw / aeroYaw) * yawSense
                            : 0.0;
  const double aileron = aeroRoll > kSurfaceUseful * std::max(profile.rcsRollTorque, 1.0)
                             ? clampUnit(demandRoll / aeroRoll) * rollSense
                             : 0.0;

  // Whatever the surfaces did not supply. Signed effectiveness is already in the
  // level, so the torque delivered is the level times the magnitude.
  const double suppliedPitch = std::fabs(elevator) * aeroPitch * (elevator * pitchSense < 0 ? -1.0 : 1.0);
  const double suppliedYaw = std::fabs(rudder) * aeroYaw * (rudder * yawSense < 0 ? -1.0 : 1.0);
  const double suppliedRoll = std::fabs(aileron) * aeroRoll * (aileron * rollSense < 0 ? -1.0 : 1.0);

  const double rcsPitch = profile.rcsPitchTorque > 0.0
                              ? clampUnit((demandPitch - suppliedPitch) / profile.rcsPitchTorque)
                              : 0.0;
  const double rcsYaw = profile.rcsYawTorque > 0.0
                            ? clampUnit((demandYaw - suppliedYaw) / profile.rcsYawTorque)
                            : 0.0;
  const double rcsRoll = profile.rcsRollTorque > 0.0
                             ? clampUnit((demandRoll - suppliedRoll) / profile.rcsRollTorque)
                             : 0.0;

  // Once the wheels are down the attitude loop stops flying the vehicle.
  //
  // Everything above computes the rotation still owed against a commanded
  // attitude, and on the ground that quantity is meaningless: the vehicle's
  // pitch and bank are set by its undercarriage, not by its wings, and an
  // elevator still trying to correct them will lift the nose off the runway or
  // press the gear into it, while an aileron will put a wingtip down. Neither
  // is a correction any more.
  //
  // The jets go silent: on the ground they are pushing against the runway.
  //
  // This used to say the rudder stays, because the vehicle still has to be
  // steered along the centreline. It does not stay - see the block inside the
  // branch. It was silenced as an isolation step and the departure it was
  // suspected of causing turned out to be the wheel brakes, so the rudder is
  // still silent and the rollout tracks the centreline without it, converging
  // from 28 m to 2 m on the flight of 2026-08-27. Ground steering is still owed
  // as its own loop; until it exists, saying the rudder steers is not true.
  if (command.rolling || state.onGround) {
    // Nothing steers on the ground until the departure is understood.
    //
    // This is an isolation step, and it is deliberate. Two attempts to tame the
    // rudder have now flown and the recording of the second one is unambiguous:
    // the branch fires from the first sample of the rollout, the aileron, the
    // elevator and all three jet axes read exactly zero, and the rudder obeys
    // its quarter-travel bound and its rate limit to the digit. The vehicle
    // departed anyway, on the rudder alone.
    //
    // Measured 2026-08-27, touchdown at 139 m/s with 0.31 deg of bank:
    //   t+0.4  yaw error +0.55 deg  ->  rudder -0.185
    //   t+0.5  yaw error +0.67 deg  ->  rudder -0.250, on the bound
    //   t+1.5  rudder pinned at -0.250, bank -0.99 and turning
    //   t+2.0  bank +17, altitude 7.2 m and RISING - it flew off the runway
    //   t+2.7  bank +40, altitude 8.9 m, nothing left to recover with
    // Half a degree of heading error asked for a quarter of the rudder travel.
    // That is the AIRBORNE yaw loop's gain, and at 130 m/s it yaws hard enough
    // to roll a swept wing onto its side.
    //
    // The rate limit made it worse rather than better: a rate limited actuator
    // inside a closed loop is lag, and lag is how a stable loop is turned into
    // an oscillating one. The yaw error alternated and grew with the bound and
    // the limit both in force.
    //
    // So the rudder is silenced and the vehicle is left to roll on its wheels
    // and its brakes. That was written as an isolation step with a promise to
    // add steering back as its own loop.
    //
    // ANSWERED 2026-08-28, and the answer is that it is not needed. Seven
    // consecutive rollouts of the 400 km deorbit, every one of them:
    //
    //     touchdown 2 m off the centreline
    //     stop      within 1 m
    //     worst excursion on the roll   2 m
    //     rudder used                   never, 0.00 throughout
    //
    // The runway is 45 m wide. A vehicle that stays inside two metres of the
    // centreline with nothing steering it does not have a steering problem, and
    // the one time a steering loop WAS flown it put the vehicle off the runway
    // at 130 m/s on half a degree of heading error.
    //
    // So this is not a gap waiting to be filled. It is a loop the vehicle does
    // not need, and adding one would be adding a way to fail to something that
    // does not currently fail. If a crosswind case or a different vehicle ever
    // shows drift, sim3dof now models the rollout and can score a loop before it
    // is flown - which is what was missing when the first one was written.
    groundRudder_ = 0.0;

    appliedAileron_ = 0.0;
    appliedElevator_ = 0.0;
    appliedRudder_ = groundRudder_;
    appliedRcsPitch_ = 0.0;
    appliedRcsYaw_ = 0.0;
    appliedRcsRoll_ = 0.0;

    vessel->SetControlSurfaceLevel(AIRCTRL_AILERON, 0.0);
    vessel->SetControlSurfaceLevel(AIRCTRL_ELEVATOR, 0.0);
    vessel->SetControlSurfaceLevel(AIRCTRL_RUDDER, 0.0);
    vessel->SetAttitudeRotLevel(0, 0.0);
    vessel->SetAttitudeRotLevel(1, 0.0);
    vessel->SetAttitudeRotLevel(2, 0.0);
    vessel->SetThrusterGroupLevel(THGROUP_MAIN, 0.0);
  } else {
    // NOTHING NON-FINITE REACHES THE VESSEL.
    //
    // Orbiter takes what it is given. One NaN into a control level and the
    // vessel's own state is NaN on the next step, and from there the flight is
    // over - position, velocity and altitude all read nan and nothing recovers.
    //
    // Measured on the Habana deorbit of 2026-08-31. One second before the state
    // went non-finite the terminal phase reset itself with the vehicle 6227 km
    // from the runway at 75 km and Mach 20, which is nowhere near where a
    // terminal reset belongs, and the next log line reads
    // "height -nan(ind) m". The guidance fault that produced it is a separate
    // matter and has to be found; this is about the module not being able to
    // destroy a vehicle whatever it computes.
    //
    // Named, not swallowed. The levels go to zero, which for surfaces and jets
    // is neutral, and the reason is written to the log once per occurrence so a
    // recording still says what happened. Silently substituting a plausible
    // number would be worse than the crash.
    const bool finite = std::isfinite(aileron) && std::isfinite(elevator) &&
                        std::isfinite(rudder) && std::isfinite(rcsPitch) &&
                        std::isfinite(rcsYaw) && std::isfinite(rcsRoll) &&
                        std::isfinite(command.throttle);
    if (!finite) {
      if (!reportedNonFinite_) {
        reportedNonFinite_ = true;
        oapiWriteLogV("DeorbMFD: REFUSED a non-finite command - aileron %f elevator %f "
                      "rudder %f rcs %f %f %f throttle %f. Effectors held at zero.",
                      aileron, elevator, rudder, rcsPitch, rcsYaw, rcsRoll,
                      command.throttle);
      }
      vessel->SetControlSurfaceLevel(AIRCTRL_AILERON, 0.0);
      vessel->SetControlSurfaceLevel(AIRCTRL_ELEVATOR, 0.0);
      vessel->SetControlSurfaceLevel(AIRCTRL_RUDDER, 0.0);
      vessel->SetAttitudeRotLevel(0, 0.0);
      vessel->SetAttitudeRotLevel(1, 0.0);
      vessel->SetAttitudeRotLevel(2, 0.0);
      vessel->SetThrusterGroupLevel(THGROUP_MAIN, 0.0);
      groundRudder_ = 0.0;
      appliedAileron_ = appliedElevator_ = appliedRudder_ = 0.0;
      appliedRcsPitch_ = appliedRcsYaw_ = appliedRcsRoll_ = 0.0;
    } else {
      groundRudder_ = rudder;
      appliedAileron_ = aileron;
      appliedElevator_ = elevator;
      appliedRudder_ = rudder;
      appliedRcsPitch_ = rcsPitch;
      appliedRcsYaw_ = rcsYaw;
      appliedRcsRoll_ = rcsRoll;

      vessel->SetControlSurfaceLevel(AIRCTRL_AILERON, aileron);
      vessel->SetControlSurfaceLevel(AIRCTRL_ELEVATOR, elevator);
      vessel->SetControlSurfaceLevel(AIRCTRL_RUDDER, rudder);
      vessel->SetAttitudeRotLevel(0, rcsPitch);
      vessel->SetAttitudeRotLevel(1, rcsYaw);
      vessel->SetAttitudeRotLevel(2, rcsRoll);
      vessel->SetThrusterGroupLevel(THGROUP_MAIN, std::clamp(command.throttle, 0.0, 1.0));
    }
  }

  // Wheel brakes. Documented as both together, and SetWheelbrakeLevel takes
  // which = 0 for exactly that.
  appliedWheelBrake_ = std::clamp(command.wheelBrake, 0.0, 1.0);
  vessel->SetWheelbrakeLevel(appliedWheelBrake_, 0, true);

  state_.bankError = errorRoll;
  state_.pitchDemand = inertiaPitch > 0.0 ? demandPitch / inertiaPitch : 0.0;
  state_.pitchAvail = pitchAccel;
  state_.pitchIntegral = pitchIntegral_.value;
  state_.pitchRate = avel.x;
  state_.angularRate = std::sqrt(avel.x * avel.x + avel.y * avel.y + avel.z * avel.z);
  state_.pitchAeroShare = (aeroPitch + profile.rcsPitchTorque) > 0.0
                              ? aeroPitch / (aeroPitch + profile.rcsPitchTorque)
                              : 0.0;
  state_.aoaError = errorPitch;
  state_.yawError = errorYaw;
  state_.pointingError = angle;
  // pitchRateDemand was the same expression as pitchDemand a few lines above,
  // under a second name, and neither was recorded under the second one. Kept
  // once. rollRateDemand is not a duplicate - it is the only published number
  // from the ROLL loop, and the roll and yaw loops having no telemetry at all is
  // what made a yaw oscillation on the runway impossible to diagnose today
  // without changing the code first.
  state_.rollRateDemand = demandRoll / inertiaRoll;
  state_.rollAvail = rollAccel;
  state_.rollIntegral = rollIntegral_.value;
  state_.rollRate = avel.z;
  // What went to the vessel, not what was worked out on the way there.
  //
  // These fields are documented in the header as "level actually written" and
  // were not. The ground branch above rewrites every one of them and none of
  // that reached the recording, so three separate attempts to decide whether
  // the branch was even firing had to be abandoned: the trace showed the rudder
  // and the yaw jets at full travel on the runway, which is exactly what the
  // branch exists to prevent, and it was not possible to tell from the file
  // whether the branch had run and the trace was stale or the branch had not
  // run at all.
  state_.aileron = appliedAileron_;
  state_.elevator = appliedElevator_;
  state_.rudder = appliedRudder_;
  state_.rcsRoll = appliedRcsRoll_;
  state_.wheelBrake = appliedWheelBrake_;
  state_.rcsPitch = appliedRcsPitch_;
  state_.rcsYaw = appliedRcsYaw_;
  state_.throttle = command.throttle;
  // How much of the pitch axis is in use, for the guidance to see.
  //
  // The fraction of the COMBINED moment, not the larger of the two fractions.
  // Two effectors act on this axis and they do not share a scale: the elevator
  // gives 9.28 N m per pascal, so at entry pressure it is by far the stronger,
  // while the jets give a flat 39936 N m whatever the pressure. Taking the
  // larger fraction says the axis is exhausted the moment either one reaches its
  // stop, and the elevator reaches its stop routinely and early - the vessel's
  // own table needs more than full elevator merely to trim twenty degrees.
  //
  // Measured on the entry of 2026-08-25 at 3853 Pa: elevator 1.00, jets 0.89.
  // The old expression reported 1.00, meaning no authority left, while eleven
  // per cent of the jets' moment was still unused. On the combined scale the
  // same instant reads 0.67. The guidance backs off its demand on this number,
  // so reporting it high makes the guidance give up while the vehicle can still
  // fly, and reporting it saturated makes it give up entirely.
  const double surfaceMoment = profile.elevatorPitchTorquePerPa * state.dynPressure;
  const double jetMoment = profile.rcsPitchTorque;
  const double total = surfaceMoment + jetMoment;
  state_.pitchAuthority =
      total > 0.0
          ? std::min((std::fabs(elevator) * surfaceMoment + std::fabs(rcsPitch) * jetMoment) / total,
                     1.0)
          : std::max(std::fabs(elevator), std::fabs(rcsPitch));
  state_.rollSaturated = std::fabs(aileron) >= 1.0 && std::fabs(rcsRoll) >= 1.0;
  state_.pitchSaturated = std::fabs(elevator) >= 1.0 && std::fabs(rcsPitch) >= 1.0;
}

void Effectors::apply(VESSEL *vessel, const VehicleProfile &profile,
                      const VehicleState &state, const Command &command, double dt) {
  if (!vessel || dt <= 0.0) return;
  if (!command.valid) {
    // The core is explicitly declining to fly. Leaving the last deflection on
    // the surfaces would be the worst of both worlds.
    release(vessel);
    return;
  }

  // One attitude controller for every phase.
  //
  // There used to be two: a thrust axis path for the burn and an aerodynamic
  // path for the glide, closing on different quantities with different code.
  // They disagreed, and the disagreement was the tumble. There is only one
  // question here, which rotation is still owed, and the answer does not depend
  // on whether the torque that removes it comes from a jet or from a surface.
  if (command.attitudeValid) {
    holdAttitude(vessel, profile, state, command, dt);
  }

  // --- speedbrake and gear --------------------------------------------------
  //
  // Neither is reachable through the generic vessel interface on the stock
  // DeltaGlider: both live in its own subsystems and are driven from the
  // keyboard. SendBufferedKey is a VESSEL member, so a plugin holding a plain
  // pointer can raise the same event the pilot would.
  //
  // The key state buffer is passed explicitly rather than left null. That is
  // not tidiness: the airbrake reads the control modifier off whatever buffer
  // it is handed, so a user who happens to be holding control while the
  // autopilot commands extend would get retract instead.
  // Rounding with hysteresis, because this is where the chatter is made.
  //
  // The guidance emits a continuous demand and this is the only place it is
  // quantised, so this is the only place that can decide how much the demand
  // has to move before the mechanism does. Plain rounding switches on a demand
  // that dithers by a hundredth around a boundary, and the airbrake is a
  // physical three-position lever: on 2026-08-25 it changed position eighty-six
  // times in one approach, once a second for the last quarter of it.
  //
  // A notch is held until the demand is a fifth of a notch past the boundary
  // that would leave it. That is wide enough to swallow any dither the loops
  // above produce and narrow enough that a real change of demand still moves
  // the lever within a cycle.
  //
  // Fixing it here rather than in the guidance also keeps the guidance honest:
  // a law that has to be smoothed so an effector will behave is a law written
  // around its actuator.
  constexpr double kNotchHysteresis = 0.2;
  const double demand = std::clamp(command.speedbrake, 0.0, 1.0) * kSpeedbrakeNotches;
  int wanted = speedbrakeNotch_;
  if (demand > speedbrakeNotch_ + 0.5 + kNotchHysteresis) {
    wanted = static_cast<int>(std::floor(demand - kNotchHysteresis + 0.5));
  } else if (demand < speedbrakeNotch_ - 0.5 - kNotchHysteresis) {
    wanted = static_cast<int>(std::ceil(demand + kNotchHysteresis - 0.5));
  }
  wanted = std::clamp(wanted, 0, static_cast<int>(kSpeedbrakeNotches));
  char keystate[256] = {0};

  // FIRST, MAKE THE POSITION TRUE RATHER THAN ASSUMED - ONE PRESS AT A TIME.
  //
  // Retracting is idempotent at the stop, so pressing retract once per notch
  // drives the brake shut from wherever the pilot left it. But NOT all in one
  // frame: the DeltaGlider's airbrake decides "extend or retract" from where
  // its lever is at the moment of the keypress, and the lever takes a quarter
  // of a second to travel while the surface takes near two. Two presses in one
  // frame both read the same lever and collapse into one movement - found by
  // the review of 2026-09-01. So one press, then wait out the travel, then the
  // next; only after the last wait is the belief allowed to say "shut".
  // release() clears the flag so the next engagement does it again.
  if (!speedbrakeKnown_) {
    speedbrakeShutTimer_ -= std::max(dt, 0.0);
    if (speedbrakeShutTimer_ <= 0.0) {
      if (speedbrakeShutPresses_ < kSpeedbrakeNotches) {
        keystate[OAPI_KEY_LCONTROL] = static_cast<char>(0x80);
        vessel->SendBufferedKey(OAPI_KEY_B, true, keystate);
        keystate[OAPI_KEY_LCONTROL] = 0;
        ++speedbrakeShutPresses_;
        speedbrakeShutTimer_ = 2.0;  // the surface's travel, with margin
      } else {
        speedbrakeNotch_ = 0;
        speedbrakeKnown_ = true;
        oapiWriteLog(const_cast<char *>(
            "DeorbMFD: speedbrake driven shut so its position is known, not assumed"));
      }
    }
  }
  // While the drive-shut is in progress the notch logic stays silent - it
  // would be commanding from a position that is not yet true - but the REST of
  // this function keeps running: an early return here would also swallow the
  // gear command, and the touchdown-trial scenario engages seconds before the
  // gear is needed.
  if (speedbrakeKnown_) {
    while (speedbrakeNotch_ < wanted) {
      vessel->SendBufferedKey(OAPI_KEY_B, true, keystate);
      ++speedbrakeNotch_;
    }
    while (speedbrakeNotch_ > wanted) {
      keystate[OAPI_KEY_LCONTROL] = static_cast<char>(0x80);
      vessel->SendBufferedKey(OAPI_KEY_B, true, keystate);
      keystate[OAPI_KEY_LCONTROL] = 0;
      --speedbrakeNotch_;
    }
  }

  // The gear is a toggle with no readback, so the state has to be tracked. It
  // is assumed up until the first command, which is what a vehicle on an entry
  // trajectory is.
  if (!gearKnown_) {
    gearDown_ = false;
    gearKnown_ = true;
  }
  if (command.gearDown != gearDown_) {
    vessel->SendBufferedKey(OAPI_KEY_G, true, keystate);
    gearDown_ = command.gearDown;
  }

  state_.speedbrakeNotch = speedbrakeNotch_;
  state_.gearDown = gearDown_;
}

void Effectors::release(VESSEL *vessel) {
  if (!vessel) return;
  vessel->SetControlSurfaceLevel(AIRCTRL_AILERON, 0.0);
  vessel->SetControlSurfaceLevel(AIRCTRL_ELEVATOR, 0.0);
  vessel->SetControlSurfaceLevel(AIRCTRL_RUDDER, 0.0);
  vessel->SetAttitudeRotLevel(0, 0.0);
  vessel->SetAttitudeRotLevel(1, 0.0);
  vessel->SetAttitudeRotLevel(2, 0.0);
  vessel->SetThrusterGroupLevel(THGROUP_MAIN, 0.0);
  appliedWheelBrake_ = 0.0;
  vessel->SetWheelbrakeLevel(0.0, 0, true);
  // The integrators go with it. A steady moment held against on the way out is
  // not the same moment on the way back in, and starting the next engagement
  // with the last one's accumulated error is a bump nobody commanded.
  rollIntegral_ = AxisIntegral{};
  pitchIntegral_ = AxisIntegral{};
  yawIntegral_ = AxisIntegral{};
  state_ = EffectorState{};

  // The speedbrake position is no longer known: between now and the next
  // engagement the pilot may put it anywhere. gearKnown_ deliberately survives,
  // because the gear is a state the vehicle keeps and this one is a belief the
  // autopilot only earns by driving it.
  speedbrakeKnown_ = false;
  speedbrakeShutPresses_ = 0;
  speedbrakeShutTimer_ = 0.0;
}

}  // namespace adapter
}  // namespace deorb

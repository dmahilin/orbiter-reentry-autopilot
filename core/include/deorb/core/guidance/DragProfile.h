// The reference drag profile the entry guidance tracks.
//
// Structure from the Shuttle entry guidance design (Harpold and Graves, 1979).
// The controller is identical across entry phases; only the reference changes,
// so the reference is a separate object with one job: given a velocity, say
// what drag acceleration the vehicle should be feeling, and how that reference
// changes with velocity.
//
// The whole profile carries one multiplicative scale factor. Range control uses
// it: predicted range is the integral of V / D_ref dV, so scaling the reference
// by k divides the predicted range by k exactly, and the range loop needs no
// iteration.

#ifndef DEORB_CORE_GUIDANCE_DRAGPROFILE_H
#define DEORB_CORE_GUIDANCE_DRAGPROFILE_H

#include "deorb/core/GuidanceParams.h"
#include "deorb/core/Phase.h"
#include "deorb/core/Types.h"
#include "deorb/core/VehicleProfile.h"

namespace deorb {
namespace guidance {

// What the entry can still reach from a given speed. The deorbit burn does not
// have to place the vehicle on the runway centreline: it has to place it inside
// this, and the entry guidance takes out the rest with bank.
//
// maxCrossrange is an upper bound, not a plan. It is computed for a single
// reversal at the midpoint, which is the most lateral offset the vehicle could
// ever reach. The lateral loop does not fly that: it holds bank sign until the
// azimuth error leaves a velocity-dependent deadband and then reverses, several
// times over an entry, which nulls the error continuously instead of building
// it up and taking it out again. Several small reversals cost energy that one
// big one does not, so the flown capability is always below this bound.
//
// Targeting must therefore aim well inside it. usableCrossrange applies the
// margin from the guidance parameters and is the number to compare against.
struct Footprint {
  double minRange = 0.0;       // at maximum profile scale: steepest, shortest [m]
  double maxRange = 0.0;       // at minimum profile scale: shallowest, longest [m]

  // The range the reference flies at scale one, its own natural shape.
  //
  // Published because it is what targeting should aim at, and the midpoint
  // between the two extremes above is not it. The midpoint is a number halfway
  // along a line segment and means nothing physically; the nominal is the
  // profile flying itself. Aiming at the midpoint asked this vehicle for six
  // thousand three hundred kilometres when its profile wanted four thousand,
  // which stretched the reference towards its shallow limit, and a stretched
  // reference is a low drag reference: the vehicle spent six minutes and three
  // thousand kilometres of range descending at full bank before it caught the
  // profile at all.
  double nominalRange = 0.0;   // at profile scale 1.0 [m]
  double maxCrossrange = 0.0;  // theoretical bound, single reversal [m]
  double usableCrossrange = 0.0;  // maxCrossrange times the targeting margin [m]
};

// What the range loop learned this cycle.
//
// This replaced a bool out-parameter, and the reason is not tidiness. The bool
// said only that a limit had been touched, said it about a value computed from
// the scale currently flown rather than from what the profile can fly, and was
// silently false for a range demand of zero or less, which is the worst case
// there is. A caller cannot size a response to a bool, so it discarded it.
//
// Returning numbers means the guidance has to name the case it is in.
struct RangeSolution {
  double scale = 1.0;          // clamped; what the reference should be set to
  double requiredScale = 1.0;  // unclamped; outside the limits means saturated
  double minRange = 0.0;       // at maxProfileScale: the shortest flyable [m]
  double maxRange = 0.0;       // at minProfileScale: the longest flyable [m]
  double demand = 0.0;         // the range asked for, echoed back [m]

  // Signed metres by which the demand lies outside what the profile can fly.
  // Negative: too much energy for the range left, and nothing steeper is
  // allowed. Positive: not enough, and nothing shallower reaches. Exactly zero
  // inside the footprint, so it is continuous across the boundary and there is
  // no switch to chatter and no hysteresis constant to invent.
  double margin = 0.0;
};

// The attitude the entry flies at a given Mach, from the vehicle profile's own
// schedule: the entry attitude above the bleed-off Mach, the terminal attitude
// at the terminal interface, linear between them.
//
// It lives beside the reference profile rather than inside the guidance
// strategy because both need it and they must agree. The strategy commands it;
// the profile predicts with it.
double scheduledAoa(const VehicleProfile &vehicle, double taemMach, double mach);

class DragProfile {
 public:
  // The terminal interface as a SPEED, which is what the range integrals need.
  // The interface itself is a Mach number; this is the ONE place it is
  // converted, and it converts at sea level sound speed for the same reason
  // machAt does: the answer must not depend on whether a flight condition has
  // been set, because the deorbit planner asks it in vacuum.
  double taemSpeed() const;

  void configure(const GuidanceParams &params, const PlanetModel &planet,
                 const VehicleProfile &vehicle);

  // Scale applied to every phase reference. Clamped to the profile scale limits
  // from the guidance parameters.
  void setScale(double scale);
  double scale() const { return scale_; }

  // Mass, attitude and Mach, needed to turn the load factor and dynamic
  // pressure limits into a ceiling on reference drag.
  //
  // Mach is passed rather than derived from a speed, because the profile is
  // parameterised by GROUND speed (it is a range against velocity relation)
  // while the aerodynamic coefficients depend on AIRSPEED. With wind those are
  // different numbers and deriving one from the other silently picks the wrong
  // one. Until this is set, drag() returns the unlimited reference.
  void setFlightCondition(double mass, double aoa, double mach, double groundSpeed);

  // The Mach and the attitude the vehicle will have at a given profile speed.
  //
  // These exist because a range prediction integrates from the current speed
  // down to the terminal interface, and the aerodynamics are not the same all
  // the way down: the angle of attack is scheduled to bleed off, lift to drag
  // rises with it, and the load factor ceiling on drag falls in proportion.
  // Predicting with the attitude the vehicle happens to be holding now claims
  // a braking authority it will not have.
  double machAt(double speed) const;
  double aoaAt(double speed) const;

  // The drag ceiling at this speed, from the load factor and dynamic
  // pressure limits. Very large when no flight condition has been set.
  double dragCeiling(double speed) const;

  // The dynamic pressure the pitch effectors can hold this attitude against.
  double dynPressureLimitAt(double aoa) const;

  // The highest angle of attack the vehicle can actually GET TO from the one it
  // is holding, at this dynamic pressure.
  //
  // Not the same question as whether an attitude is holdable, and the
  // difference is the whole reason this exists. The measured holding curve is
  // not monotonic: it falls to a minimum near twenty degrees, where the wing's
  // lift coefficient peaks and so does the nose-down moment. So a vehicle at
  // fourteen degrees asked for forty has to pass through a band it cannot hold,
  // and it stops in the band. Both ends of the range can be perfectly holdable
  // while the path between them is not.
  //
  // Measured in Orbiter on the 400 km deorbit of 2026-08-27: at Mach 2.7 with
  // 3000 Pa the range solution saturated, the guidance commanded forty degrees
  // in a single cycle against fourteen being flown, and the vehicle reached
  // eighteen and sat there for the remaining twenty seconds of the entry. The
  // 3-DOF model reproduces it from the same curve and nothing else.
  //
  // So the search walks upward from where the nose is and stops at the first
  // angle the effectors could not hold. Commanding beyond that point is asking
  // for an attitude that does not exist, and it costs the loop its integral and
  // the vehicle the drag it could have had at a reachable angle.
  double reachableAoa(double fromAoa, double toAoa, double dynPressure) const;

  // The heaviest mass that can fly the whole entry with the nose where the
  // schedule wants it, at this radius. Zero when the profile cannot answer.
  //
  // Every limit of an entry scales with mass, and this one scales with it
  // exactly one for one: the dynamic pressure a glide needs is m (g - V^2/r)
  // over S Cl. It is therefore the first thing to check and the cheapest thing
  // to fix, because propellant that has already done its work is simply mass.
  double maxEntryMass(double radius) const;

  // Which phase the reference is in at this velocity. Preentry is not a
  // reference-profile phase and is decided by measured drag, not velocity.
  Phase phaseForVelocity(double speed) const;

  // Reference drag acceleration [m/s^2] and its derivative with respect to
  // velocity [1/s] at the given speed and radius. The radius matters only for
  // the equilibrium glide segment, where the reference depends on gravity and
  // the centrifugal term.
  double drag(double speed, double radius) const;

  // Lift to drag at the attitude the schedule will be holding at this speed.
  // Public because the guidance needs it to decide when rotating the lift
  // vector is worth anything at all, which is what ends the open loop phase.
  double liftToDragAt(double speed) const;
  double dragSlope(double speed, double radius) const;

  // Reference altitude rate [m/s]. Follows from differentiating the exponential
  // atmosphere along the reference: hdot = H (dD/dV - 2 D / V), with H the
  // atmospheric scale height. Zero scale height yields zero.
  double altitudeRate(double speed, double radius) const;

  // Reference vertical acceleration [m/s^2], the time derivative of
  // altitudeRate along the reference.
  double altitudeAccel(double speed, double radius) const;

  // Altitude the reference implies at a given speed.
  //
  // The profile is a drag against velocity relation and the atmosphere turns
  // that into a height: D = rho(h) V^2 S Cd / 2m inverts for h. It is the same
  // relation altitudeRate already differentiates, written out rather than
  // differentiated, and it is how the entry knows what altitude it will be at
  // when it reaches the terminal interface. That figure was a hardcoded
  // 30 km, and the vehicle was arriving at 36.8.
  double referenceAltitude(double speed, double radius) const;

  // Attitude that raises the drag ceiling by the demanded factor, searched in
  // the vehicle's own table between the scheduled attitude and the entry
  // attitude. Returns the scheduled attitude when no factor is needed and the
  // entry attitude when the table cannot supply it.
  //
  // This is the entry's largest energy control and it was not being used. The
  // ceiling is n_max g / sqrt(1 + (L/D)^2), so it is lift to drag that decides
  // how hard the vehicle may brake, and lift to drag is what angle of attack
  // moves. Between the scheduled 10 degrees and the entry 50 the ceiling more
  // than doubles.

  // The attitude at which the shortest track this profile can fly equals the
  // track that is left, found by bisection on the attitude itself.
  //
  // This exists because computing the attitude from LAST cycle's range solution
  // is a delayed feedback with a loop gain far above one, and it oscillated:
  // the attitude alternated between the schedule and the entry attitude on
  // successive half seconds, taking the reference drag with it. Solving the
  // fixed point inside the cycle removes the delay rather than damping it, so
  // there is no relaxation factor and nothing to tune.
  //
  // Monotone by construction: raising the attitude lowers lift to drag, which
  // raises the load factor ceiling, which raises the reference and shortens the
  // track. Mutates the flight condition, which is why it is not const; the
  // caller must set the condition it wants afterwards.
  double aoaForRange(double demand, double fromSpeed, double radius, double scheduledAoa,
                     double mass, double mach, double groundSpeed);

  // The largest attitude that still leaves the bank channel some authority.
  //
  // aoaForRange only ever RAISES the attitude: it is an energy lever, spent to
  // shorten the track. This is the opposite lever and it is spent on control.
  // The vertical channel commands cos(bank) = required lift-to-drag over
  // available, and clamps it at one; once clamped the bank sits at wings level,
  // there is nothing left to move in either direction, and the lateral channel
  // has stopped existing. Lowering the attitude raises the available
  // lift-to-drag and unclamps it.
  //
  // MEASURED on the Habana entry of 2026-08-30: at forty degrees the reference
  // demanded 2.02 against 1.84 available, and the bank was exactly zero from
  // Mach 18.6 all the way to Mach 2.1 - eleven hundred seconds with no lateral
  // control of any kind, during which the vehicle accumulated 396 km of offset
  // that nothing was able to take out.
  //
  // Searched by SCAN and not by bisection, which is the difference from
  // aoaForRange. The drag coefficient of this vehicle is not monotone in
  // attitude - it peaks near twenty degrees, where the lift coefficient does -
  // so the ratio being tested has an interior maximum and a bisection would
  // converge on the wrong side of it.
  //
  // Returns scheduledAoa unchanged when the attitude may not be spent, which is
  // above the profile's hold Mach, or when the schedule already has authority.
  // Mutates the flight condition, as aoaForRange does, and leaves it at the
  // attitude returned.
  double aoaForBankAuthority(double verticalDemand, double speed, double radius,
                             double scheduledAoa, double mass, double mach);

  // Range flown between two velocities under the reference, from
  // dR/dV = -V/D. Integrated numerically because the equilibrium glide segment
  // has no closed form once the radius varies.
  double predictedRange(double fromSpeed, double toSpeed, double radius) const;

  // Solve the reference scale that flies the range still to go, and report how
  // that demand sits against what this profile can actually deliver.
  //
  // The caller is required to act on the report. A range loop pinned to its
  // limit is flying a reference it already knows cannot make the range, and
  // every cycle it spends doing that is a cycle the vehicle could have spent
  // lengthening its ground track instead.
  RangeSolution solveForRange(double rangeToGo, double speed, double radius) const;

  // What the entry can still reach from this speed, independent of the current
  // scale. This is the acceptance region the deorbit burn has to aim into.
  //
  // Crossrange comes from integrating the heading change the vehicle can
  // produce at the bank limit along the reference profile: with lift equal to
  // (L/D) times drag, the heading turns at (L/D) sin(bank) / V per unit time,
  // and the ground track integrates that. It uses the vehicle's measured
  // lift-to-drag ratio, so it is a property of the vehicle rather than a rule
  // of thumb.
  Footprint footprint(double speed, double radius) const;

 private:
  double unscaledDrag(double speed, double radius) const;
  double equilibriumDrag(double speed, double radius) const;
  // Range flown between two velocities at an explicitly given scale. The one
  // integrator behind both predictedRange and the footprint edges, so those two
  // can never disagree about what the profile can fly.
  double rangeIntegral(double scale, double fromSpeed, double toSpeed, double radius) const;

  GuidanceParams params_;
  PlanetModel planet_;
  VehicleProfile vehicle_;
  double scale_ = 1.0;
  double mass_ = 0.0;
  double aoa_ = 0.0;
  double mach_ = 0.0;
  double speed_ = 0.0;
};

}  // namespace guidance
}  // namespace deorb

#endif  // DEORB_CORE_GUIDANCE_DRAGPROFILE_H

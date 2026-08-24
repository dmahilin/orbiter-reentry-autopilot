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
  double maxCrossrange = 0.0;  // theoretical bound, single reversal [m]
  double usableCrossrange = 0.0;  // maxCrossrange times the targeting margin [m]
};

class DragProfile {
 public:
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
  void setFlightCondition(double mass, double aoa, double mach);

  // The drag ceiling at this speed, from the load factor and dynamic
  // pressure limits. Very large when no flight condition has been set.
  double dragCeiling(double speed) const;

  // Which phase the reference is in at this velocity. Preentry is not a
  // reference-profile phase and is decided by measured drag, not velocity.
  Phase phaseForVelocity(double speed) const;

  // Reference drag acceleration [m/s^2] and its derivative with respect to
  // velocity [1/s] at the given speed and radius. The radius matters only for
  // the equilibrium glide segment, where the reference depends on gravity and
  // the centrifugal term.
  double drag(double speed, double radius) const;
  double dragSlope(double speed, double radius) const;

  // Reference altitude rate [m/s]. Follows from differentiating the exponential
  // atmosphere along the reference: hdot = H (dD/dV - 2 D / V), with H the
  // atmospheric scale height. Zero scale height yields zero.
  double altitudeRate(double speed, double radius) const;

  // Reference vertical acceleration [m/s^2], the time derivative of
  // altitudeRate along the reference.
  double altitudeAccel(double speed, double radius) const;

  // Range flown between two velocities under the reference, from
  // dR/dV = -V/D. Integrated numerically because the equilibrium glide segment
  // has no closed form once the radius varies.
  double predictedRange(double fromSpeed, double toSpeed, double radius) const;

  // The scale that would make predictedRange equal the range still to fly.
  // Returns the clamped value; unclamped tells the caller the range demand was
  // outside what the profile can deliver.
  double scaleForRange(double rangeToGo, double speed, double radius,
                       bool &clamped) const;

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
  double rangeAtScale(double scale, double fromSpeed, double toSpeed, double radius) const;
  double liftToDragAt(double speed) const;

  GuidanceParams params_;
  PlanetModel planet_;
  VehicleProfile vehicle_;
  double scale_ = 1.0;
  double mass_ = 0.0;
  double aoa_ = 0.0;
  double mach_ = 0.0;
};

}  // namespace guidance
}  // namespace deorb

#endif  // DEORB_CORE_GUIDANCE_DRAGPROFILE_H

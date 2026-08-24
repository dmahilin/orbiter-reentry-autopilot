// Terminal area energy management, heading alignment and landing.
//
// The v1 implementation of ITerminal, and the only one. It takes the vehicle
// from the terminal interface, roughly Mach 2 and 30 km, to wheel stop.
//
// Geometry, following the Shuttle scheme: the vehicle flies to a circle tangent
// to the extended runway centreline, turns around it until it is pointing down
// the runway, rolls out onto the centreline, descends a steep outer glide slope
// with the speedbrake managing energy, flares onto a shallow inner slope, and
// touches down.
//
// Nothing here is scheduled by hand. The glide slopes come from the vehicle's
// own lift-to-drag ratio with and without speedbrake, the heading alignment
// radius from the turn the vehicle can hold at the terminal interface speed,
// and the flare altitude from the pull-up radius needed to change flight path
// angle from the outer slope to the inner one. Those were four invented numbers
// and are now four derived ones.

#ifndef DEORB_CORE_TERMINAL_TAEMTERMINAL_H
#define DEORB_CORE_TERMINAL_TAEMTERMINAL_H

#include "deorb/core/terminal/ITerminal.h"

namespace deorb {
namespace terminal {

// Everything the terminal phase works out for itself from the vehicle, exposed
// so the MFD and the harness can show it and the tests can check it.
struct DerivedGeometry {
  double outerGlideSlope = 0.0;  // [rad], positive magnitude of a descent
  double innerGlideSlope = 0.0;  // [rad]
  double hacRadius = 0.0;        // [m]
  double flareAltitude = 0.0;    // above the runway [m]
  double finalDistance = 0.0;    // centreline distance from threshold to the
                                 // heading alignment tangency point [m]
  double approachSpeed = 0.0;    // [m/s]
  double touchdownSpeed = 0.0;   // [m/s]
  double bestGlideAoa = 0.0;     // attitude of best lift-to-drag [rad]
  double bestLiftToDrag = 0.0;

  // The ground range this phase consumes between the terminal interface and
  // touchdown. The entry range control aims to arrive with exactly this much
  // left, so it has to be measured rather than assumed.
  double consumedRange = 0.0;  // [m]
};

class TaemTerminal : public ITerminal {
 public:
  const char *name() const override { return "TAEM"; }

  bool configure(const VehicleProfile &profile, const PlanetModel &planet,
                 std::string &error) override;

  void reset(const VehicleState &state, const nav::NavSolution &navSolution,
             const Target &target) override;

  Phase phase() const override { return phase_; }

  Command update(const VehicleState &state, const nav::NavSolution &navSolution,
                 const Target &target, double dt) override;

  double consumedRange() const override { return geometry_.consumedRange; }

  bool finished(const VehicleState &state) const override;

  const Diagnostics &diagnostics() const override { return diagnostics_; }

  const DerivedGeometry &geometry() const { return geometry_; }

  // Which leg of the terminal phase is being flown. Exposed for display; the
  // Phase enum is coarser because it is shared with the entry guidance.
  enum class Leg { Acquire, Hac, Final, Flare, Rollout, Stopped };
  Leg leg() const { return leg_; }
  static const char *legName(Leg leg);

 private:
  // Position in the runway frame: origin at the threshold, x along the landing
  // direction so an approaching vehicle has negative x, y to the right.
  struct RunwayFrame {
    double x = 0.0;
    double y = 0.0;
    double distanceToThreshold = 0.0;
    double headingError = 0.0;  // vehicle heading minus runway heading [rad]
  };

  RunwayFrame runwayFrame(const VehicleState &state, const Target &target) const;

  // Reference altitude above the runway at a given distance out on final.
  double glideSlopeAltitude(double distanceToThreshold) const;

  // Angle of attack that produces the lift needed to hold a commanded flight
  // path angle. This is the force balance, not a gain.
  // Angle of attack that holds a reference airspeed. Pitch holds speed and
  // the speedbrake holds the path, which is how a steep-approach glider is
  // flown and is stable where the reverse assignment is not.
  double aoaForSpeed(const VehicleState &state, double referenceSpeed) const;

  double bankForHeading(const VehicleState &state, double desiredHeading) const;

  VehicleProfile vehicle_;
  PlanetModel planet_;
  DerivedGeometry geometry_;

  Phase phase_ = Phase::Taem;
  Leg leg_ = Leg::Acquire;
  int hacSide_ = 1;  // +1 when the alignment circle lies right of the centreline
  bool stopped_ = false;
  double touchdownTime_ = -1.0;

  Diagnostics diagnostics_;
};

}  // namespace terminal
}  // namespace deorb

#endif  // DEORB_CORE_TERMINAL_TAEMTERMINAL_H

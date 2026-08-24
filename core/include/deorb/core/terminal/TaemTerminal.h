// Terminal area energy management, heading alignment and landing.
//
// Structure follows NASA TM-104744, "Space Shuttle Entry Terminal Area Energy
// Management", Moore 1991, which documents the flown Shuttle design. The parts
// taken from it are named below so the code can be checked against the source.
//
//   Phases 0 to 3: S-turn, heading alignment acquisition, alignment turn,
//     pre-final approach. Section 3.9.
//
//   Vertical control is on ALTITUDE, not energy. Section 2.1 records that the
//     Shuttle started with an energy controller and changed to an altitude
//     controller, because firm energy control in a headwind biases altitude low
//     and dynamic pressure high, which is the opposite of what flying into that
//     headwind needs. Energy appears instead as a pair of constraint
//     controllers either side of the altitude one.
//
//   The commanded vertical acceleration is a second order controller whose
//     gains come from a chosen natural frequency and damping ratio rather than
//     from tuning. Section 3.10 specifies damping just under critical, 0.9.
//
//   Constraints combine by median selection, so the nominal altitude command
//     governs until a bound is violated and the violated bound takes over with
//     no mode switch and no discontinuity. Section 3.1.
//
//   The alignment path is a spiral, not a circle: RTURN = RF + R1 psi.
//     Section 3.7. A constant radius is the pre-1982 design.
//
//   Speedbrake is proportional plus integral on dynamic pressure error.
//     Section 3.11.
//
//   Bank per phase: S-turn at the limit, acquisition proportional to the
//     heading error to the tangent, alignment turn on radius and radius rate
//     with a centrifugal feed forward, pre-final on lateral offset and its
//     rate. Section 3.12.
//
// What is NOT taken from the Shuttle is any number describing a vehicle. The
// glide slopes, the alignment radius, the flare altitude and the approach
// attitude are computed from this vehicle's own drag polar, speedbrake area and
// turn performance.

#ifndef DEORB_CORE_TERMINAL_TAEMTERMINAL_H
#define DEORB_CORE_TERMINAL_TAEMTERMINAL_H

#include "deorb/core/terminal/ITerminal.h"

namespace deorb {
namespace terminal {

// Everything the terminal phase works out for itself from the vehicle.
struct DerivedGeometry {
  double outerGlideSlope = 0.0;  // steep reference, speedbrake out [rad]
  double innerGlideSlope = 0.0;  // shallow reference, flown decelerating [rad]
  double hacRadius = 0.0;        // spiral radius at rollout, RF [m]
  double hacRadiusGain = 0.0;    // R1 in RTURN = RF + R1 psi [m/rad]
  double flareAltitude = 0.0;    // above the runway [m]
  double finalDistance = 0.0;    // threshold to alignment tangency [m]
  double approachSpeed = 0.0;    // [m/s]
  double touchdownSpeed = 0.0;   // [m/s]
  double bestGlideAoa = 0.0;     // attitude of best lift-to-drag [rad]
  double bestLiftToDrag = 0.0;
  double referenceDynPressure = 0.0;  // held on the outer slope [Pa]

  // Ground range this phase consumes. The entry aims to arrive with this much
  // still to fly, and asks for it rather than being told.
  double consumedRange = 0.0;  // [m]
};

// What the guidance is doing right now, for display and for the harness.
struct TerminalState {
  double predictedRange = 0.0;    // around the spiral to the runway [m]
  double referenceAltitude = 0.0;
  double altitudeError = 0.0;
  double referenceEnergy = 0.0;   // energy over weight [m]
  double energyError = 0.0;
  double maxEnergy = 0.0;
  double minEnergy = 0.0;
  double turnRadius = 0.0;        // current spiral radius [m]
  double turnAngle = 0.0;         // remaining alignment turn [rad]
  double lateralError = 0.0;      // from the extended centreline [m]
  bool energyHigh = false;        // above the upper bound, S-turn territory
  bool energyLow = false;         // below the lower bound, nothing left to spend
  const char *limiter = "";       // which constraint won the median selection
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
  const TerminalState &terminalState() const { return terminal_; }

  // TM-104744 phase numbering, kept so the code reads against the document.
  enum class Leg { STurn = 0, Acquire = 1, HacTurn = 2, Prefinal = 3, Flare, Rollout, Stopped };
  Leg leg() const { return leg_; }
  static const char *legName(Leg leg);

 private:
  struct RunwayFrame {
    double x = 0.0;  // along the landing direction, negative on approach
    double y = 0.0;  // right of the centreline
    double range = 0.0;
    double headingError = 0.0;
  };

  RunwayFrame runwayFrame(const VehicleState &state, const Target &target) const;

  // Ground track predictor of section 3.7: range to the runway the long way,
  // around the alignment spiral. Everything downstream is a function of this
  // and not of straight line distance, which is what makes the reference
  // profiles hold through the turn.
  double predictedRange(const RunwayFrame &frame, const VehicleState &state,
                        double &turnAngle, double &turnRadius) const;

  double referenceAltitude(double predicted) const;
  double referenceAltitudeRate(double predicted, double speed) const;
  double referenceEnergy(double predicted) const;

  // Second order controller, gains from the natural frequency and damping
  // ratio rather than tuned separately. Returns commanded vertical
  // acceleration.
  double verticalCommand(double error, double rateError) const;

  // Commanded vertical acceleration turned into an attitude through the force
  // relation of section 3.10, not through a gain.
  double aoaForVerticalAccel(const VehicleState &state, double verticalAccel,
                             double bank) const;

  double spiralRadius(double turnAngle) const;

  VehicleProfile vehicle_;
  PlanetModel planet_;
  DerivedGeometry geometry_;
  TerminalState terminal_;

  // Controller design constants, chosen once from a natural frequency and a
  // damping ratio instead of being tuned individually.
  double verticalFrequency_ = 0.0;  // [rad/s]
  double verticalDamping_ = 0.0;

  Phase phase_ = Phase::Taem;
  Leg leg_ = Leg::Acquire;
  int hacSide_ = 1;
  bool stopped_ = false;
  double speedbrakeIntegral_ = 0.0;

  Diagnostics diagnostics_;
};

}  // namespace terminal
}  // namespace deorb

#endif  // DEORB_CORE_TERMINAL_TAEMTERMINAL_H

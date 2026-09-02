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
//   The spiral is also resized in flight, section 3.8's RF filter. Growing the
//     radius lengthens the path around the turn and so spends energy; shrinking
//     it saves energy. The Shuttle only ever shrinks, because its speedbrake and
//     its S-turn cover the other direction; here it works both ways, since a
//     vehicle with a different speedbrake may not have that spare authority.
//
//   The vertical command carries an attitude floor as well as a load factor
//     ceiling. Section 2.5 asks for a lower pitch limit as one more midval on
//     the vertical command, to stop the vehicle losing energy on the backside
//     of the lift-to-drag curve. The Shuttle's own limits were flown for; this
//     floor is computed instead from the fact that this vehicle's drag
//     coefficient rises monotonically with angle of attack across the whole
//     usable polar, which makes unloading a drag reduction and therefore never
//     an energy dump.
//
//   Speedbrake is proportional plus integral on dynamic pressure error,
//     section 3.11, biased by energy error, section 2.4's CR89979.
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
  double turnBankLimit = 0.0;    // tightest turn the stall margin allows [rad]
  double turnBankNominal = 0.0;  // bank the circle is actually sized at [rad]

  // The transition between the two straight segments, as a piece of the
  // reference trajectory rather than as a mode.
  //
  // A vehicle on a twenty degree path and a vehicle on a one and a half degree
  // path are separated by an arc that costs real height and real ground, and
  // pretending the two lines meet leaves that arc to be improvised by whatever
  // code notices the corner. Written into the reference, the flare stops being
  // a manoeuvre the guidance has to detect and becomes a stretch of the path it
  // is already tracking.
  //
  // Ranges here are measured to the THRESHOLD and are positive short of it, so
  // the steep aim point is positive and the touchdown aim point is negative on
  // the same axis. Both are real: the Orbiter User Manual, section 12.8, places
  // this runway's PAPI, set for the steep slope, two kilometres in FRONT of the
  // threshold, and its VASI, set for the shallow one, 670 m BEHIND it.
  double steepAim = 0.0;       // where the steep line meets the ground [m]
  double touchdownAim = 0.0;   // where the shallow line does, past the threshold [m]
  double flareEntry = 0.0;     // height the arc leaves the steep line at [m]
  double flareRadius = 0.0;    // of the arc joining the two lines [m]
  double flareStart = 0.0;     // range at which the arc begins [m]
  double flareEnd = 0.0;       // range at which it rejoins the shallow line [m]
  double flarePeakLoad = 0.0;  // load factor on the arc [g], for the log

  double finalDistance = 0.0;    // threshold to alignment tangency [m]
  double approachSpeed = 0.0;    // [m/s]
  double touchdownSpeed = 0.0;
  double wheelBrakeSpeed = 0.0;   // [m/s]
  double bestGlideAoa = 0.0;     // attitude of best lift-to-drag [rad]
  double bestLiftToDrag = 0.0;
  double referenceDynPressure = 0.0;  // held on the outer slope [Pa]

  // Ground range this phase consumes, at the nominal interface altitude. The
  // entry aims to arrive with this much still to fly, and asks for it rather
  // than being told. Use consumedRangeFrom() when the arrival altitude is known.
  double consumedRange = 0.0;   // [m]
  double alignmentRange = 0.0;  // the part that is not the descent leg [m]
};

// What the guidance is doing right now, for display and for the harness.
struct TerminalState {
  double predictedRange = 0.0;    // around the spiral to the runway [m]
  double referenceAltitude = 0.0;
  double altitudeError = 0.0;
  double referenceEnergy = 0.0;   // energy over weight [m]
  double energyError = 0.0;
  double maxEnergy = 0.0;
  double returnCost = 0.0;
    // How far sideways the return from the S-turn will carry the vehicle
    // before its heading error is gone. The S-turn stops this far short of
    // the centreline so that the return ends on it.
    double returnDrift = 0.0;   // energy the way back from an S-turn will spend [m]
  double minEnergy = 0.0;
  double turnRadius = 0.0;        // current spiral radius [m]
  double turnAngle = 0.0;         // remaining alignment turn [rad]
  double turnRadiusTrim = 0.0;    // RF filter output, over the derived RF [m]
  double lateralError = 0.0;      // from the extended centreline [m]
  bool energyHigh = false;        // above the upper bound, S-turn territory
  bool energyLow = false;         // below the lower bound, nothing left to spend
  double minDynPressure = 0.0;    // airspeed floor for the current bank [Pa]
  bool speedLimited = false;      // the airspeed floor is the binding constraint
  bool speedRecovery = false;     // below the lift peak: flying for airspeed only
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
  double consumedRangeFrom(double interfaceAltitude) const override;

  bool finished(const VehicleState &state) const override;

  // Vertical loop bandwidth [rad/s]. Exposed because it is derived rather than
  // configured, and a derived number nobody can read back is a number nobody
  // can catch being wrong. This one was wrong by a factor of ten for the whole
  // life of the file.
  double verticalFrequency() const { return verticalFrequency_; }
  // What reset() decided and why, so a wrong decision is visible rather than
  // inferred from the leg three seconds later.
  const std::string &startReport() const override { return startReport_; }
  double referenceDynPressure() const { return geometry_.referenceDynPressure; }

  // The reference path, both forms, public because they are derived rather than
  // configured and a derived number nobody can read back is a number nobody can
  // catch being wrong. Two of them were, by ten and twenty kilometres.
  //
  // referenceAltitude is the landing glide slope. The split pair is the energy
  // reference the terminal area flies before that slope is captured: the same
  // energy line, but divided into height and speed by the dynamic pressure the
  // approach is flown at rather than by a fixed velocity head.
  double referenceAltitude(double predicted) const;
  double referenceAltitudeRate(double predicted, double speed, double fpa) const;
  double referenceEnergy(double predicted) const;
  double referenceDensity(double height) const;
  double referenceSplitAltitude(double predicted) const;
  double referenceSplitSpeed(double predicted) const;
  double referenceSplitAltitudeRate(double predicted) const;

  const Diagnostics &diagnostics() const override { return diagnostics_; }

  const DerivedGeometry &geometry() const { return geometry_; }

  // One line naming every derived number, for the log. Reconstructing these by
  // hand from the source has produced a wrong diagnosis every time it was
  // tried, so the module states them itself.
  const std::string &geometryReport() const { return geometryReport_; }
  const TerminalState &terminalState() const { return terminal_; }

  HacGeometry hacGeometry() const override;
  void setApproachSide(int side) override;
  void setApproachDetour(double detour) override { approachDetour_ = detour; }
  double referenceHeightAt(double range) const override { return referenceAltitude(range); }
  double referenceSplitAt(double range) const override { return referenceSplitAltitude(range); }
  double referenceEnergyAt(double range) const override { return referenceEnergy(range); }
  bool approachCommitted() const override;

  // TM-104744 phase numbering, kept so the code reads against the document.
  // The legs that are left after the route took the lateral channel.
  //
  // STurn, Acquire and HacTurn are gone. They were the horizontal path - a
  // heading law, an S-turn for surplus energy, and a turn onto the alignment
  // circle - and the route builds and flies all three now. What remains is
  // vertical: the final straight, which IS the steep glide slope, the flare
  // arc off it, and the rollout.
  //
  // Their removal is not a tidy-up. That machinery joined its legs by
  // conditions rather than by geometry, and on the flight of 2026-08-31 it
  // commanded a turn onto a circle the vehicle was not on, crossed the approach
  // axis twice and met the ground seventeen kilometres short. Keeping it as a
  // fallback was argued for and refused by the owner, in the plainest terms:
  // it cannot land, which is why the new one was written.
  enum class Leg { Prefinal = 3, Flare, Rollout, Stopped };
  Leg leg() const { return leg_; }
  bool inTouchdownStage() const override { return leg_ >= Leg::Flare; }
  void setRouteDistance(double metres) override { routeRemaining_ = metres; }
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



  // Radius of the flare arc at the allowed load factor.

  // Load factor the flare arcs are DRAWN at, half the vehicle's allowance, so
  // the rest is available to catch up with.

  // Second order controller, gains from the natural frequency and damping
  // ratio rather than tuned separately. Returns commanded vertical
  // acceleration.
  double integralGain(double wn) const;
  double verticalCommand(double error, double rateError) const;
  double verticalCommand(double error, double rateError, double wn, double sizingError) const;

  // Commanded vertical acceleration turned into an attitude through the force
  // relation of section 3.10, not through a gain.
  double aoaForVerticalAccel(const VehicleState &state, double verticalAccel,
                             double bank) const;

  // Lowest dynamic pressure the guidance may fly at, in the given bank. Built
  // from the vehicle's own lift peak, its reference area and its current mass,
  // so the only thing in it that is not derived is the margin.
  // The largest attitude whose total aerodynamic load fits the design limit.
  double boundToLoadFactor(const VehicleState &state, double aoa) const;
  double stallDynPressure(const VehicleState &state, double bank) const;

  // Bank the airspeed floor reserves authority for, so that sitting on the
  // floor does not forbid the turn the floor was raised for.
  double manoeuvreBank(double currentBank) const;

  double spiralRadius(double turnAngle) const;

  // Radius at rollout actually being flown: the derived RF plus whatever the
  // energy filter has trimmed it by.
  double rolloutRadius() const;

  // Section 3.8's RF filter. Resizes the spiral so the remaining ground track
  // absorbs an energy error the vertical loop and the speedbrake will not.
  // Resizes the alignment spiral so the vehicle rolls out ON its glide slope.
  //
  // The turn is the last place the path length can still be changed, so it is
  // the last place a height error can be removed by geometry rather than by
  // flying. Working on the altitude error and not the energy error is the point:
  // the final straight inherits whatever this leaves behind.
  void updateRadiusTrim(const RunwayFrame &frame, const VehicleState &state,
                        double altitudeError, double deadbandHeight, double turnAngle,
                        double dt);

  VehicleProfile vehicle_;
  PlanetModel planet_;
  DerivedGeometry geometry_;
  TerminalState terminal_;

  // Controller design constants, chosen once from a natural frequency and a
  // damping ratio instead of being tuned individually.
  std::string startReport_;
  // The sink hold, latched at its top so the reference is a line between two
  // fixed points rather than a function of what it is controlling.
  bool sinkHoldStarted_ = false;
  double sinkHoldEntry_ = 0.0;   // sink rate when the hold began [m/s]
  double sinkHoldTop_ = 1.0;     // height it began at [m]
  bool captured_ = false;   // the glide slope has been reached from above
  // Whether the vehicle has ever been above the glide slope. Latched, because
  // the question is about history and not about this instant: a vehicle that
  // dips below the slope for one cycle has still reached it from above.
  bool aboveGlideSlope_ = false;
  // The vertical acceleration the load factor allows, kept because the
  // integrator has to know where saturation is to know when to stop.
  double allowance_ = 0.0;
  double verticalFrequency_ = 0.0;
  double finalFrequency_ = 0.0;   // the straight, sized on the flare entry height

  // Bandwidth for the flare, sized on the flare itself rather than on the
  // approach, because the two manoeuvres differ by a factor of twenty in the
  // error they have to remove and by two orders of magnitude in the time.
  double flareFrequency_ = 0.0;  // [rad/s]
  double verticalDamping_ = 0.0;

  // Integral on the altitude error.
  //
  // A second order PD cannot hold a moving reference without a standing
  // offset, and this reference moves the whole time: it is a function of the
  // range still to fly and the range closes at the approach speed. The offset
  // it leaves is not cosmetic. Measured on 2026-08-25 it put the flight path
  // vector into the ground twelve hundred metres short of the threshold and
  // held it there all the way down.
  std::string geometryReport_;
  // Latched attitude for the last few metres, and whether it is being held.

  double verticalIntegral_ = 0.0;      // [m/s^2]

  // What the vertical channel asks for and does not get.
  //
  // aoaForVerticalAccel inverts a force model to turn a wanted vertical
  // acceleration into an attitude. In the 3-DOF model that inversion is exact,
  // because the same model then flies. In Orbiter it is not, and the difference
  // is not small: measured through the flare of the 400 km deorbit, the vehicle
  // delivered 0.394 m/s2 LESS than commanded, on 97 samples, consistently.
  //
  // Carried through the twelve seconds of the flare that is metres per second of
  // extra sink, and it is the whole of the 176 m the vehicle lands short of its
  // aim point. The integral cannot remove it: sized on three periods of a loop
  // running at 0.136 rad/s, it needs minutes and the flare lasts seconds.
  //
  // So it is measured instead, from the sink rate the vehicle actually achieved
  // against the acceleration it was actually asked for, and added back. Nothing
  // here needs to know WHY the inversion is off - gear drag, the speedbrake, the
  // tabulated polar at one degree of angle of attack - only by how much.
  //
  // Flown on the 400 km deorbit, against the flight before it that differed in
  // nothing else:
  //
  //     flare tracking   -0.36 m/s mean  ->  +0.00, worst 0.02
  //     sink at touchdown  1.86 m/s      ->  1.30
  //     glide slope below 1000 m, mean   ->  -1.3 m to -0.8 m, no failures
  //     touchdown        494 m, 176 SHORT of the aim point -> 837 m, 167 long
  //
  // The last line is not a regression. The 670 m aim point was calibrated with
  // the bias present, so it was carrying the correction; with the flare tracking
  // its reference to two hundredths of a metre per second, where the vehicle
  // touches down is now set by the geometry rather than by a control offset, and
  // the aim point can be calibrated honestly.
  //
  // Scored over the 36 case dispersion grid it costs nothing: worst 133.1 and
  // mean 24.5 against 134.5 and 23.1. The 3-DOF model has no inversion error to
  // correct - the same force model flies as is inverted - so the bias sits near
  // zero there, which is the right answer for a model that is self-consistent.
  double verticalAccelBias_ = 0.0;     // [m/s^2], filtered
  double lastHdot_ = 0.0;              // [m/s], for the difference
  double lastVerticalAccel_ = 0.0;     // [m/s^2], what was asked last cycle
  bool haveLastVertical_ = false;
  // Whether last cycle's command was at a bound. When it was, the vehicle got
  // the bound and not the command, so the difference between them says nothing
  // about the force inversion and everything about the limiter.
  bool lastVerticalSaturated_ = false;
  double verticalIntegralLimit_ = 0.0; // [m/s^2]

  // Lateral loop on final, sized the same way the vertical one is: from a
  // requirement rather than by choosing a gain.
  double lateralFrequency_ = 0.0;  // [rad/s]

  // Altitude error the vertical loop is sized against, in metres, derived from
  // this vehicle's flare altitude rather than written down.
  double sizingAltitudeError_ = 0.0;  // [m]

  Phase phase_ = Phase::Taem;
  Leg leg_ = Leg::Prefinal;
  double routeRemaining_ = -1.0;
  int hacSide_ = 1;
  bool sideChosen_ = false;  // set by setApproachSide, so reset stops guessing

  // The real ground track detour of the approach being flown to, or negative
  // when nobody has said. See setApproachDetour.
  double approachDetour_ = -1.0;
  bool stopped_ = false;
  double speedbrakeIntegral_ = 0.0;
  double radiusTrim_ = 0.0;

  // Bank this phase commanded last cycle. The airspeed floor rises as 1/cos of
  // it, so it has to come from somewhere; taking it from here rather than from
  // the vehicle state keeps the entry phase's 90 degree bank out of the first
  // terminal cycle, where it would trip the floor on a vehicle that is fine.
  double lastBank_ = 0.0;
  // The attitude and speedbrake this phase commanded last cycle, for the same
  // reason: the cost of the way home has to be priced at the configuration the
  // vehicle is actually in, not at the one it is about to be given.
  double lastAoa_ = 0.0;
  double lastBrake_ = 0.0;
  double desiredHeadingLast_ = 0.0;

  // Latched: below the lift peak there is no attitude that holds the vehicle
  // up, so there is nothing left for the median to choose between and range is
  // no longer the problem worth working on.
  bool speedRecovery_ = false;

  Diagnostics diagnostics_;
};

}  // namespace terminal
}  // namespace deorb

#endif  // DEORB_CORE_TERMINAL_TAEMTERMINAL_H

// Entry guidance strategy interface.
//
// One implementation exists in v1: drag-profile tracking for a lifting entry.
// Bank-only capsule entry, ballistic entry and powered descent are later
// versions and must fit behind this interface without changing it, which is why
// the interface talks about reference and error rather than about drag.

#ifndef DEORB_CORE_GUIDANCE_IGUIDANCE_H
#define DEORB_CORE_GUIDANCE_IGUIDANCE_H

#include <string>
#include <vector>

#include "deorb/core/Phase.h"
#include "deorb/core/Types.h"
#include "deorb/core/guidance/DragProfile.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/core/nav/Nav.h"

namespace deorb {
namespace guidance {

// Whether the range demand is inside the set of trajectories this strategy can
// produce at all.
//
// Not the same statement as "a limit was touched". Every range loop touches its
// limit briefly without consequence. This says the demand is outside what the
// law can fly, which has to be annunciated and has to be scored, and which the
// two directions answer differently: long is recoverable by spending track,
// short is not recoverable at all in an unpowered vehicle.
enum class EnergyState {
  Nominal,  // the range demand is inside what the strategy can fly
  High,     // too much energy for the range left; nothing steeper is allowed
  Low       // not enough energy; nothing the law can fly stretches that far
};

inline const char *energyStateName(EnergyState state) {
  switch (state) {
    case EnergyState::Nominal: return "NOMINAL";
    case EnergyState::High: return "HIGH";
    case EnergyState::Low: return "LOW";
  }
  return "UNKNOWN";
}

// What the strategy is regulating right now, in whatever unit it regulates.
// The MFD plots reference against actual without knowing which law is running.
struct Diagnostics {
  const char *regulatedQuantity = "";  // e.g. "DRAG"
  double reference = 0.0;              // commanded value of that quantity
  double actual = 0.0;                 // measured value
  double error = 0.0;                  // actual minus reference
  double rangeError = 0.0;             // predicted range minus range to go [m]
  double commandedBankMagnitude = 0.0; // before the sign is applied [rad]
  int bankSign = 1;                    // +1 or -1, set by the lateral loop
  bool lateralReversalPending = false;

  // Where the vehicle is across the line the plan asked it to hold, and how
  // wide that corridor is. Both zero when no line was given and the deadband is
  // flying. Positive is to the LEFT of the line's course, which is the sign
  // convention nav::crossTrackToLine states.
  double aimCrossTrack = 0.0;    // [m]
  double aimCorridor = 0.0;      // half width [m]

  // How far the reversal is brought FORWARD: the excursion the vehicle is
  // predicted to add after the command, while the bank rolls across and the
  // heading closes. The law switches at aimCorridor - aimLead, and the
  // difference is not small - measured, switching at the edge itself let the
  // vehicle run to 4.4 times it.
  double aimLead = 0.0;          // [m], zero unless the position law is flying

  // The same prediction, published whichever law is flying, because it is also
  // the test that decides WHICH law flies: the position law is used only where
  // the excursion fits inside the corridor. Capped at 1e9 so a recording stays
  // numeric when the vehicle has no lateral acceleration at all.
  double aimExcursion = 0.0;     // [m]

  // Which of the two lateral laws is flying.
  //
  // The position law holds a corridor about the aim line. It can only do that
  // where the vehicle can arrest its outward motion inside the corridor, and at
  // entry speed it cannot: measured on 2026-08-31, the vehicle spent 5.6 per
  // cent of one entry inside its own +-50 km corridor, wandering to 369 km
  // either side, with a reversal "pending" for 97 per cent of the flight and
  // three reversals actually taken. The corridor was not a band; it was a line
  // the vehicle crossed on the way past.
  //
  // So above the crossover the AZIMUTH law flies instead - a deadband on the
  // heading error, scheduled on speed, which is a quantity the vehicle can
  // hold. The crossover needs no constant of its own: it is aimLead against
  // aimCorridor, the predicted excursion against the band it has to fit in.
  bool lateralPositionLaw = false;

  // Whether the range demand is flyable at all, and by how much it is not.
  //
  // rangeError above is the tracking error of a loop that still has authority.
  // These say whether it has any. A run can hold rangeError near zero for ten
  // minutes and then grow it to 140 km without either number changing
  // character, so the state has to be reported separately from the error.
  EnergyState energyState = EnergyState::Nominal;
  double rangeMargin = 0.0;  // signed [m]: negative long, positive short

  // Azimuth offset the range recovery is holding to lengthen the ground track.
  // Zero when not recovering. Published rather than acted on directly: it is
  // handed to the lateral loop as a deadband, never as a bank, so bank
  // magnitude stays the range loop's and bank sign stays the crossrange loop's.
  double sTurnAzimuth = 0.0;  // [rad]

  // How far above its schedule the attitude is being held to buy drag. The one
  // number that says whether the entry is using its largest energy control.
  double aoaBias = 0.0;  // [rad]

  // The angle of attack ceiling the authority protection is imposing, in
  // radians, or zero when it is not acting.
  //
  // Recorded because it is the only thing that can lower the commanded entry
  // attitude - the energy modulation can only raise it - and without it in the
  // black box an attitude of three degrees at Mach 26 has no visible cause.
  double aoaCeiling = 0.0;
};

class IGuidance {
 public:
  virtual ~IGuidance() = default;

  virtual const char *name() const = 0;

  // Accepts the vehicle profile and planet. Returns false and fills error when
  // the profile lacks something this strategy needs.
  virtual bool configure(const VehicleProfile &profile, const PlanetModel &planet,
                         std::string &error) = 0;

  // Called once when the strategy takes control.
  virtual void reset(const VehicleState &state, const nav::NavSolution &navSolution) = 0;

  // Told by the autopilot what the terminal phase will consume, so range
  // control can aim to arrive with that much still to fly.
  virtual void setTerminalRange(double range) = 0;

  // The line the entry is to hold, and how far either side of it it may stray.
  //
  // The line is the great circle through the plan's aim point on the plan's aim
  // heading - that is, the planned ground track from where the vehicle was when
  // the plan was made to where the entry has to end. halfWidth is the corridor:
  // the bank sign flips at its edges and holds between them, so the vehicle
  // weaves down the line instead of chasing a heading.
  //
  // This is the third lateral law this project has flown, and the first with a
  // destination in it. The other two are worth recording because each failed in
  // a way this one is built not to.
  //
  // The AZIMUTH DEADBAND reversed on the heading error to the runway, so it
  // corrected only what had already gone wrong. Measured 2026-08-29 on a 10700
  // km run: the vehicle entered 954 km off the approach plane, the deadband
  // took that to 932 km on the OTHER side - a swing of 1886 km - and then flew
  // home at 30 to 57 degrees to the target. At 57 degrees only 54 per cent of
  // the ground speed closes range, and 575 km of the 615 km undershoot was
  // ground track flown sideways.
  //
  // The SOLVED REVERSAL SCHEDULE replaced it with two speeds to flip at,
  // computed by the plan. It was blind: speed says nothing about where the
  // vehicle is, so nothing corrected a reversal that came out wrong. Flown, it
  // chose an excursion of 1515 km off the great circle and turned the long
  // entries from hundreds of kilometres of miss into thousands. It is deleted
  // rather than kept beside this one, because two lateral laws is how a vehicle
  // ends up holding neither.
  //
  // A halfWidth of zero means no plan, and then the deadband stays as the
  // fallback. That is deliberate: a strategy asked to fly without a plan should
  // fly the way it always did rather than not at all.
  virtual void setAimLine(double lat, double lon, double bearing, double halfWidth) = 0;

  // Whether the vehicle is inside the capture zone, fed in each cycle by
  // whoever owns the zone.
  //
  // available says whether there is a zone to be inside of at all. A flight
  // with no runway loaded has no zone, and then the handover falls back to the
  // speed alone rather than waiting for a condition that can never be met.
  // heightExcess is how far ABOVE the zone's height window the vehicle is at
  // its present position and speed, in metres; zero when inside, below, or
  // when no window is open. It is the one number the entry can steer on to
  // arrive INSIDE the window instead of merely reaching its ground track: the
  // owner's rendered Habana flight of 2026-08-31 handed the terminal phase a
  // vehicle 15 km above the window ceiling, and the alignment turn is not
  // flyable with that much energy still aboard.
  virtual void setCaptureZone(bool available, bool inside, double heightExcess) = 0;

  // THE ROUTE, when one is being flown, and the lever swap that comes with it.
  //
  // Agreed with the owner on 2026-08-31 and set out in doc/taem-route-plan.md.
  // Above the attitude hold Mach the angle of attack is thermal protection and
  // BANK is the drag loop's only lever, which is how this guidance has always
  // worked. Below it the attitude is free, so the levers change hands: the
  // energy goes to the attitude and the speedbrake, and the bank goes to the
  // route and to nothing else.
  //
  // The strategy does not compute any of this. It is handed the answers - the
  // bank the route tracker wants, the attitude and brake the route's energy
  // channel wants, and how much of the ROUTE the entry still has to fly, turns
  // included, which replaces a great circle range that never charged for them.
  //
  // valid false leaves every one of those choices where it has always been, so
  // a strategy running without a route behaves exactly as before.
  virtual void setRouteCommand(bool valid, double bank, double aoa, double speedbrake,
                               double remainingEntryRange) = 0;

  // What this strategy can reach from the given state: the range window and the
  // crossrange it can take out. The deorbit burn aims into this and nothing
  // else, which is what keeps the burn from having to know anything about
  // aerodynamics.
  virtual Footprint footprint(const VehicleState &state) const = 0;

  // The reference profile this strategy flies, for a planner to copy and probe
  // at states the vehicle is not in. Null for a strategy that has no drag
  // profile - the plan then has no entry segment, which is a shorter plan and
  // not a broken one.
  virtual const DragProfile *dragProfile() const { return nullptr; }

  // Altitude at which this strategy expects to start working, so the burn knows
  // where to aim. Derived from the vehicle and the atmosphere rather than
  // stated: it is the height at which the vehicle first produces the drag the
  // strategy needs to close its loop.
  //
  // The mass is a parameter because the answer is a function of wing loading and
  // wing loading is not a property of the vehicle CLASS. It was previously taken
  // from the profile's max_wing_load, which is a structural limit in newtons per
  // square metre where the formula wants kilogrammes per square metre, and the
  // two differ by a factor of 94 for this vehicle - 38 km of interface altitude.
  virtual double entryInterfaceAltitude(double mass) const = 0;

  // Altitude this strategy expects to be at when it reaches the terminal
  // interface, from its own reference rather than from an assumption. Zero when
  // the strategy has no opinion, which leaves the caller on its nominal.
  virtual double terminalInterfaceAltitude(const VehicleState &state) const = 0;

  virtual Phase phase() const = 0;

  virtual Command update(const VehicleState &state, const nav::NavSolution &navSolution,
                         const Target &target, double dt) = 0;

  // True once the terminal interface conditions are met and the terminal
  // strategy should take over.
  virtual bool handover(const VehicleState &state,
                        const nav::NavSolution &navSolution) const = 0;

  virtual const Diagnostics &diagnostics() const = 0;

  // The heaviest this strategy can fly an entry at, for a planet radius.
  //
  // Mass is the one entry limit that scales one for one with everything else:
  // the dynamic pressure a glide needs is m (g - V^2/r) over S Cl. A strategy
  // with no reference profile has no opinion and returns zero, which the caller
  // reads as "no limit stated" rather than as "zero kilograms".
  virtual double maxEntryMass(double radius) const {
    (void)radius;
    return 0.0;
  }

  // The reference this strategy is tracking, at a speed, so a display can draw
  // the curve the vehicle is being asked to fly beside the one it flew.
  //
  // A drag against velocity plot with only the flown trace on it shows that the
  // vehicle decelerated, which nobody doubted. The whole content of the picture
  // is the gap between the two curves.
  //
  // Zero means the strategy has no such reference and the display should draw
  // nothing rather than draw a line through the origin.
  virtual double referenceAt(double speed, double radius) const {
    (void)speed;
    (void)radius;
    return 0.0;
  }
};

}  // namespace guidance
}  // namespace deorb

#endif  // DEORB_CORE_GUIDANCE_IGUIDANCE_H

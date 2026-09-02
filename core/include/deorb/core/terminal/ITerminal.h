// Terminal phase strategy interface.
//
// One implementation exists in v1: TAEM, heading alignment cone and runway
// landing. Parachute sequencing and powered soft landing are later versions and
// must fit behind this interface unchanged.

#ifndef DEORB_CORE_TERMINAL_ITERMINAL_H
#define DEORB_CORE_TERMINAL_ITERMINAL_H

#include <string>

#include "deorb/core/Phase.h"
#include "deorb/core/Types.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/core/nav/Nav.h"
#include "deorb/core/terminal/HacGeometry.h"

namespace deorb {
namespace terminal {

struct Diagnostics {
  const char *regulatedQuantity = "";
  double reference = 0.0;
  double actual = 0.0;
  double error = 0.0;
  double altitudeError = 0.0;    // above or below the reference profile [m]
  double lateralError = 0.0;     // distance from the extended centreline [m]
  double energyMargin = 0.0;     // energy over weight minus the reference [m]
  bool onHac = false;            // flying the heading alignment cone
  // The glide slope has been reached from above and is now being held. Before
  // it the terminal area regulates the energy split instead, and the two
  // references differ by tens of kilometres at long range, so a recording that
  // does not say which one was in force cannot be read.
  bool captured = false;

  // True while the vehicle is deliberately turning AWAY from the alignment
  // path to spend energy. The plan view needs it: during the S-turn the run in
  // to the tangent is where the vehicle would go if it stopped now, not where
  // it is going, and drawing it as a solid path says the opposite.
  bool sTurning = false;

  // The arc the S-turn is flying, so a plan view can draw the path instead of
  // only announcing that there is one.
  //
  // Dashing the run-in to the tangent, which is what the page did before, says
  // "this is not where you are going" without saying where you are. The vehicle
  // in an S-turn is on a circle of a knowable radius, and it will stay on it
  // until it reaches the extended centreline, which is the bound the leg is not
  // allowed to cross. Both are geometry the guidance already has.
  double sTurnRadius = 0.0;   // radius of the arc being flown [m]
  int sTurnSide = 0;          // +1 turning right, -1 left, 0 not turning

  // What the vertical channel is actually tracking. Without these the channel
  // cannot be debugged from a recording at all: the commanded attitude alone
  // says nothing about whether the reference it came from was sensible, and a
  // whole approach was flown into the ground before it was clear which of the
  // two references was wrong.
  double referenceAltitude = 0.0;      // [m above the runway]
  double referenceAltitudeRate = 0.0;  // [m/s]
  double verticalAccelCommand = 0.0;   // [m/s^2]
  // The measured shortfall between the vertical acceleration commanded and the
  // one the vehicle achieved, filtered. Published because an adaptive term that
  // cannot be seen in a recording is a term nobody can argue with: through the
  // flare it reached 0.394 m/s2, which is a third of what was being asked for.
  double verticalAccelBias = 0.0;      // [m/s^2]
  double altitudeRate = 0.0;           // what the vehicle is actually doing [m/s]
  double verticalIntegral = 0.0;       // the vertical loop's integrator state

  // The alignment geometry, so the lateral channel can be read from a recording
  // instead of guessed at.
  //
  // Without these there is no way to tell from a flight whether the acquisition
  // leg is steering to a tangent that happens to lie close to the runway
  // bearing, or has degenerated and is steering at the runway itself. Those look
  // identical in every other number and want completely different fixes.
  double hacCentreX = 0.0;       // along the runway from threshold [m]
  double hacCentreY = 0.0;       // across it, signed by the chosen side [m]
  double hacRadius = 0.0;        // spiral radius where the vehicle is now [m]

  // The spiral itself, which is what is flown. RTURN = RF + R1 psi: it is wide
  // where the vehicle meets it and tightens to RF at rollout, and only at
  // rollout is it tangent to the extended centreline. Drawing one circle at the
  // current radius instead shows a path that crosses the centreline, because
  // the current radius is larger than the offset of the centre.
  double hacRolloutRadius = 0.0;  // RF [m]
  double hacRadiusGain = 0.0;     // R1 [m/rad]
  double bearingToHacCentre = 0.0;  // [rad]
  double tangentOffset = 0.0;    // angle from the centre bearing to the tangent [rad]
  double desiredHeading = 0.0;   // what the acquisition leg is steering to [rad]
  int hacSide = 0;               // +1 cone right of the centreline, -1 left

  // The vehicle in the same frame as the geometry above, so a plan view can be
  // drawn from one consistent set of numbers instead of from a range and a
  // bearing that have to be re-projected by whoever draws them.
  double vehicleX = 0.0;         // along the runway from the threshold [m],
                                 // negative while still to arrive
  double vehicleY = 0.0;         // right of the extended centreline [m]
  double vehicleHeading = 0.0;   // relative to the landing direction [rad]
  double predictedRange = 0.0;   // ground track the long way round [m]
  double finalDistance = 0.0;    // threshold to the alignment tangency point [m]
  double turnAngle = 0.0;        // alignment turn still to fly [rad]
};

class ITerminal {
 public:
  virtual ~ITerminal() = default;

  virtual const char *name() const = 0;

  // True from the moment the strategy is flying the touchdown itself - the
  // flare, the rollout, the stop. From there its own lateral machinery has the
  // vehicle and nothing outside may command the bank: this stage was flown,
  // tuned and proven long before the planned route existed, and the route has
  // nothing left to say metres above the runway.
  virtual bool inTouchdownStage() const = 0;

  // The distance to the threshold ALONG THE PLANNED ROUTE, in metres, or a
  // negative number when no route is being flown. The owner's rule of
  // 2026-09-02: distances that sequence the approach are measured along the
  // path, never as the crow flies. A route that passes four kilometres abeam
  // of the threshold on its way to the join is NOT four kilometres from
  // landing - it is thirty-three - and the flare that believed the straight
  // line put the vehicle in a field twelve kilometres out.
  virtual void setRouteDistance(double metres) = 0;

  // What the strategy decided when it was handed the vehicle, in words.
  //
  // A strategy that starts in the wrong leg produces a reference for a
  // trajectory nobody asked for, and from outside that is indistinguishable
  // from a guidance error. Saying so at the moment of the decision costs one
  // string and removes a whole class of wrong diagnosis.
  virtual const std::string &startReport() const {
    static const std::string none;
    return none;
  }

  virtual bool configure(const VehicleProfile &profile, const PlanetModel &planet,
                         std::string &error) = 0;

  virtual void reset(const VehicleState &state, const nav::NavSolution &navSolution,
                     const Target &target) = 0;

  virtual Phase phase() const = 0;

  virtual Command update(const VehicleState &state, const nav::NavSolution &navSolution,
                         const Target &target, double dt) = 0;

  // Ground range this phase consumes between the terminal interface and
  // touchdown. The entry range control has to leave exactly this much unflown,
  // so it is asked for rather than written down: a number in the profile would
  // be one more invented constant, and a wrong one puts the entry long or short
  // by the difference.
  virtual double consumedRange() const = 0;

  // The same figure for a stated interface altitude, so the entry can ask what
  // the terminal will cost from the state it expects to arrive in rather than
  // from the one that was assumed when the module was configured. The descent
  // leg is most of this number and it is linear in that altitude, so getting it
  // from an assumption instead of from the trajectory is the difference between
  // the terminal being handed the range it needs and being handed a guess.
  virtual double consumedRangeFrom(double interfaceAltitude) const = 0;

  // True at wheel stop.
  virtual bool finished(const VehicleState &state) const = 0;

  virtual const Diagnostics &diagnostics() const = 0;

  // The alignment path this strategy flies, for the approach selection to score
  // its four candidates against. A strategy with no alignment path returns an
  // invalid geometry and the selection collapses to the choice of runway end,
  // which is still worth making.
  virtual HacGeometry hacGeometry() const { return HacGeometry{}; }

  // The approach chosen for it. Selection needs the runway, the wind and the
  // vehicle's energy, none of which belong to a guidance law, so the choice is
  // made outside and handed in. Ignored by strategies that do not align.
  virtual void setApproachSide(int side) { (void)side; }

  // How much longer the ground track around the chosen cone is than the
  // straight line to the threshold.
  //
  // The terminal phase needs it to say how much range it consumes, and it
  // cannot compute it: the detour depends on the runway, the approach and where
  // the vehicle is, and this strategy is given none of them. Negative means not
  // known, and the terminal falls back to the constant half circle it used
  // before - which is wrong for every approach, by up to sixteen to one.
  virtual void setApproachDetour(double detour) { (void)detour; }

  // The terminal phase's own references, queried at an arbitrary range and
  // therefore answerable BEFORE the terminal phase starts.
  //
  // The entry has to hand over onto one of these and has never been able to see
  // any of them. It inverts one curve to place the handover and the terminal
  // then regulates a different one, and the gap between them is not small: on
  // the Habana deorbit of 2026-08-28 the vehicle arrived within 2.9 km of the
  // glide slope and 12.6 km above the height the terminal actually asked for.
  // Neither phase could see the other's number and neither was wrong by its own.
  virtual double referenceHeightAt(double range) const { (void)range; return 0.0; }
  virtual double referenceSplitAt(double range) const { (void)range; return 0.0; }
  virtual double referenceEnergyAt(double range) const { (void)range; return 0.0; }

  // True once the approach can no longer be changed. The selection is re-run
  // every cycle until this goes true, because the energy it scores against is
  // still moving; after it, a change of runway end would ask for a reversal at
  // the lowest airspeed of the flight. Defaults to committed so a strategy that
  // does not implement selection is never re-targeted behind its back.
  virtual bool approachCommitted() const { return true; }
};

}  // namespace terminal
}  // namespace deorb

#endif  // DEORB_CORE_TERMINAL_ITERMINAL_H

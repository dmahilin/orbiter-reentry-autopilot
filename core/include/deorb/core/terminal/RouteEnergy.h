// The energy channel of a planned route.
//
// Step three of the rewrite agreed on 2026-08-31. RouteTracker owns the lateral
// channel and turns the route into a bank; this owns the vertical one and turns
// the route into a speedbrake setting and an angle of attack. The two together
// are the lever swap: below Mach 9 the bank belongs to the route and nothing
// else, so the energy has to be flown with the attitude and the brake.
//
// WHERE THE ERROR COMES FROM. Not from a new model. The route already carries
// what it can dissipate - dissipationLeast and dissipationMost, priced in two
// pieces at the terminal interface - and where the vehicle sits inside that is
// Route::bandPosition: zero at the clean end, one at fully braked. The error
// this loop closes is simply the distance from where the selection put the plan
// to where the vehicle actually is. A second energy model here would be a third
// opinion about the same corridor, and this project has already paid for that
// once; see the comment on terminal::corridorHalfWidth.
//
// WHAT IT DOES NOT DO. It does not choose a route, it does not move the join -
// that is the planner, re-solving every cycle - and it does not touch bank.

#ifndef DEORB_CORE_TERMINAL_ROUTEENERGY_H
#define DEORB_CORE_TERMINAL_ROUTEENERGY_H

#include "deorb/core/Types.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/core/plan/Route.h"

namespace deorb {
namespace terminal {

struct RouteEnergyState {
  bool valid = false;

  // Where the vehicle sits in the route's own band, measured now rather than
  // when the route was chosen. Zero is the clean end and one fully braked.
  double bandPosition = 0.0;

  // How far that is from where the plan wanted it. Positive means surplus:
  // more energy than the plan allowed for, which is the brake's business.
  double error = 0.0;

  double speedbrake = 0.0;  // 0 to 1
  double aoa = 0.0;         // commanded angle of attack [rad]

  // The brake is on its stop and the error is still positive: the route can no
  // longer absorb what the vehicle is carrying, and the planner should be
  // moving the join or, failing that, saying so. Published rather than left to
  // be inferred from a saturated command.
  bool outOfBrake = false;
};

class RouteEnergy {
 public:
  void configure(const VehicleProfile &profile, const PlanetModel &planet);

  // energyHeight is above the runway: altitude plus the speed's own worth.
  // mach decides whether the attitude is free at all - above the hold Mach it
  // is thermal protection and none of this loop's business.
  RouteEnergyState update(const plan::Route &route, double energyHeight, double mach,
                          double scheduledAoa) const;

 private:
  VehicleProfile vehicle_;
  bool ready_ = false;
};

}  // namespace terminal
}  // namespace deorb

#endif

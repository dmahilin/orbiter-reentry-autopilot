// Flying a planned route: one law for every leg.
//
// Step two of the rewrite agreed on 2026-08-31 (doc/taem-route-plan.md). It
// replaces a state machine whose legs were joined by CONDITIONS - is the
// heading within ninety degrees, is the offset within a cone radius, is the
// energy high - with a path whose legs are joined by GEOMETRY. That machinery
// is what commanded an alignment turn onto a circle the vehicle was not on,
// crossed the approach axis twice and met the ground seventeen kilometres
// short on the flight the owner flew.
//
// WHAT IT DOES. Given the route and where the vehicle is, it says which leg is
// being flown, how far across that leg the vehicle sits, and what bank angle
// closes it. Nothing else: the vertical channel, the flare and the rollout are
// untouched, and the tracker never chooses a route.
//
// TWO THINGS ARE NOT A TRACKING ERROR AND ARE HANDLED SEPARATELY.
//
// First, an arc needs bank even when it is flown perfectly - the feed-forward
// atan(v^2 / (g R)) - and only the DIFFERENCE from that is a correction. A
// tracker that produced its whole command from the error would fly every arc
// wide by exactly the bank the arc needs.
//
// Second, the join distance is re-solved every cycle by the planner while the
// vehicle is on the first two legs, so the route itself moves under the
// tracker. That is deliberate - it is how accumulated error is absorbed - and
// the tracker must not treat a moved route as a step in the error. It reads
// the current route each cycle and asks where it is on THAT one; there is no
// remembered geometry to disagree with the plan.

#ifndef DEORB_CORE_TERMINAL_ROUTETRACKER_H
#define DEORB_CORE_TERMINAL_ROUTETRACKER_H

#include <cstddef>

#include "deorb/core/Types.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/core/plan/Route.h"

namespace deorb {
namespace terminal {

struct RouteTrackerState {
  bool valid = false;

  std::size_t leg = 0;        // which leg is being flown
  double alongLeg = 0.0;      // distance travelled into it [m]
  double remaining = 0.0;     // route length still ahead, including the slope [m]

  // Positive means the vehicle is to the LEFT of the path, the same convention
  // nav::crossTrackToLine states, so the two can be compared without a sign to
  // remember.
  double crossTrack = 0.0;    // [m]
  double crossRate = 0.0;     // [m/s], closing is negative when left

  double feedForwardBank = 0.0;  // what the leg needs when flown exactly [rad]
  double commandedBank = 0.0;    // what the tracker asks for [rad]

  // The vehicle has entered the final turn and the planner must stop moving
  // the join circle - see the plan document. Published rather than inferred,
  // because two parties deciding this separately is how the legs came apart
  // last time.
  bool onFinalTurn = false;
};

class RouteTracker {
 public:
  void configure(const VehicleProfile &profile, const PlanetModel &planet);

  // Where the vehicle is on this route, and the bank that flies it. The route
  // is passed every call and never stored: the planner is free to move the
  // join while the vehicle is on the first two legs, and a tracker holding its
  // own copy would fight that.
  RouteTrackerState update(const plan::Route &route, double x, double y, double heading,
                           double speed) const;

 private:
  VehicleProfile vehicle_;
  double gravity_ = 9.81;
  bool ready_ = false;
};

}  // namespace terminal
}  // namespace deorb

#endif

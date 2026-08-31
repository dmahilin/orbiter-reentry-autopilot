// The planned horizontal path from TAEM start to wheel stop.
//
// Agreed with the project owner on 2026-08-31 (doc/taem-route-plan.md) after
// the rendered Habana flight in which the leg machinery commanded a turn onto
// a circle the vehicle could not hold. The route replaces that machinery: it
// is computed ONCE, when the angle of attack becomes free at Mach 9 and bank
// becomes the route's own lever, it is drawn on the MFD exactly as computed,
// and it is flown to the ground by one tracking law.
//
// A route is a chain of legs, each an arc or a straight, continuous in
// position and heading at every joint:
//
//   [arc onto the tangent] [tangent to the cone] [cone arc] final straight
//
// where the final straight IS the steep glide slope, beginning at the cone
// tangency point. The bracketed legs may be absent: a vehicle already on the
// tangent needs no first arc, and one nearly on the axis joins the final
// straight with a single arc - the direct join, an ordinary candidate that
// simply wins when the geometry favours it, never a special case.
//
// Everything is in the runway-local east/north plane the capture zone already
// uses. Both the route and the vehicle are projected the same way at every
// step, so the tracking error is consistent even where the projection bends
// long distances by a few per cent; the flown path then differs from a great
// circle by the same bend, which is a route detail, not a navigation error.

#ifndef DEORB_CORE_PLAN_ROUTE_H
#define DEORB_CORE_PLAN_ROUTE_H

#include <vector>

namespace deorb {
namespace plan {

struct RouteLeg {
  enum class Kind { Arc, Line };
  Kind kind = Kind::Line;

  // Endpoints in the runway-local plane [m]. For an arc these are on the
  // circle; for a line they are the segment.
  double startX = 0.0, startY = 0.0;
  double endX = 0.0, endY = 0.0;

  // Arc only.
  double centreX = 0.0, centreY = 0.0;
  double radius = 0.0;      // [m]
  int direction = 1;        // +1 anticlockwise in the plane

  // Along-track length of the leg [m].
  double length = 0.0;

  // The ground speed the plan expects at the START of this leg [m/s], from
  // the descent integration. The radius of every arc was chosen for this
  // speed; if the vehicle arrives much faster the leg is not flyable and the
  // tracking must say so rather than saturate silently - that is the exact
  // failure the old machinery died of.
  double entrySpeed = 0.0;
};

struct Route {
  bool valid = false;

  // Which of the discrete choices this candidate is.
  int runwayEnd = 0;   // 0 or 1
  int coneSide = 0;    // +1 / -1, the side of the axis the cone sits on;
                       // 0 for a direct join that uses no cone
  int firstTurn = 0;   // +1 / -1 direction of the initial arc; 0 if absent

  std::vector<RouteLeg> legs;
  double totalLength = 0.0;  // [m]

  // The energy band this route can dissipate, per unit mass [J/kg]: least is
  // the clean glide at best lift-to-drag over totalLength, most is with the
  // full speedbrake and the heavy attitude. A route is admissible when the
  // energy that must be shed lies inside [least, most]; the selection prefers
  // the candidate whose requirement sits BELOW the middle of its band - close
  // to the clean side, because the brake absorbs surplus and nothing absorbs
  // deficit. The owner's decision of 2026-08-31.
  double dissipationLeast = 0.0;
  double dissipationMost = 0.0;

  // Where the route joins the steep glide slope: distance from the threshold
  // along the axis [m]. finalDistance for a cone route; less for a direct join,
  // but never closer than the stabilisation margin before the flare (kJoinFloor
  // in the builder; CANDIDATE).
  double joinDistance = 0.0;

  // The energy actually carried when this candidate was priced, as a height
  // above the runway [J/kg expressed in metres], and where it falls in the
  // band. Zero at the clean end, one at the fully braked end; the selection
  // aims below the middle.
  // The route split at the terminal interface. The entry flies the first and
  // the terminal phase the second, and only the first has any freedom in it -
  // see the two-piece pricing in RouteBuilder.
  double entryLength = 0.0;
  double terminalLength = 0.0;

  // Which of the two models priced this candidate. True above the terminal
  // interface, where the band is a range the drag profile can fly; false below
  // it, where the band is an energy the glide slope can absorb. The units of
  // dissipationLeast and dissipationMost follow this flag.
  bool pricedAsEntry = false;

  double energyAvailable = 0.0;
  double bandPosition = 0.0;
  bool admissible = false;
};

}  // namespace plan
}  // namespace deorb

#endif

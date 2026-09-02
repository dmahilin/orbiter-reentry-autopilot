// The planner for the horizontal path from TAEM start to the glide slope.
//
// Agreed with the project owner on 2026-08-31; the design is in
// doc/taem-route-plan.md and the geometry was reviewed as drawings before any
// of this was written.
//
// WHAT IT ANSWERS. Given where the vehicle is, which way it is pointing, how
// fast it is going and how much energy it is carrying, which of the candidate
// paths onto the runway should be flown - and the path itself, as legs, so that
// one tracking law can fly it and the MFD can draw the thing that is actually
// planned rather than a decorative circle.
//
// THE CANDIDATES. Two runway ends, two cones per end, two initial turn
// directions, and for each of those the direct joins in which the second circle
// is not the cone but a circle tangent to the runway axis at a chosen distance,
// sliding between the cone point and a floor that leaves room to stabilise
// before the flare. The direct join is not a special case: at the top of its
// travel it IS the cone, so the family is continuous and the selection can
// slide along it.
//
// THE SELECTION. Each candidate has an energy band - what the approach needs on
// that track, plus and minus what the speedbrake can still spend - and both
// numbers come from terminal::glideSlopeAltitude and terminal::corridorHalfWidth
// rather than from anything invented here, because the capture zone and the
// approach selection already price the same corridor and a third opinion would
// admit paths the flying code rejects. A candidate is admissible when the
// energy actually carried lies inside its band. Among the admissible ones the
// owner chose to prefer a requirement BELOW the middle of the band: near the
// clean end so the brake has little to do, but with margin on both sides,
// because surplus can be absorbed and deficit cannot.

#ifndef DEORB_CORE_PLAN_ROUTEBUILDER_H
#define DEORB_CORE_PLAN_ROUTEBUILDER_H

#include <vector>

#include "deorb/core/Types.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/core/GuidanceParams.h"
#include "deorb/core/guidance/DragProfile.h"
#include "deorb/core/nav/Runway.h"
#include "deorb/core/plan/Route.h"
#include "deorb/core/terminal/HacGeometry.h"

namespace deorb {
namespace plan {

class RouteBuilder {
 public:
  // The guidance parameters come in because the route has to be priced ABOVE
  // the terminal interface as well as below it, and only the drag profile knows
  // what the entry can fly. See entryRangeBand.
  void configure(const VehicleProfile &profile, const PlanetModel &planet,
                 const GuidanceParams &guidance, const terminal::HacGeometry &hac,
                 const nav::Runway &runway);

  bool ready() const { return ready_; }

  // The route to fly. altitude is above the mean radius, as VehicleState uses;
  // the energy is taken against the runway's own elevation.
  //
  // preferredEnd names a threshold the answer must use, or -1 for any. It is
  // honoured the way it is everywhere else in this project: a pilot who names a
  // runway has named an END, and has not chosen which side of it to fly.
  Route build(double lat, double lon, double heading, double speed, double altitude,
              int preferredEnd = -1) const;

  // Every candidate, scored, for the tests and for anything that wants to show
  // the alternatives. Ordered as they were generated, not by score.
  std::vector<Route> candidates(double lat, double lon, double heading, double speed,
                                double altitude, int preferredEnd = -1) const;

  // The route again with its DISCRETE choices held and only the join distance
  // free, which is the loop that runs every cycle.
  //
  // The owner's correction of 2026-08-31: a plan computed once at Mach 9 is
  // stale long before the cone, because the vehicle arrives with an error and
  // still has some eight hundred kilometres to fly. But re-choosing the runway
  // end or the cone side mid-flight is what the old machinery did, and it is
  // why the vehicle swung between plans and crossed the approach axis twice.
  // So the end, the side and the first turn direction come from the frozen
  // route and only the join slides - one dimension, one equation, moving
  // smoothly, and it is what absorbs the accumulated error.
  //
  // Returns the frozen route unchanged when nothing admissible is found, so a
  // vehicle is never left without a path; the caller sees admissible false.
  Route resolveJoin(const Route &frozen, double lat, double lon, double heading, double speed,
                    double altitude) const;

  // The local plane the route is expressed in, so a caller can draw it or
  // compare a position against it.
  void toPlane(double lat, double lon, double &x, double &y) const;
  void fromPlane(double x, double y, double &lat, double &lon) const;

  // The seam: the speed the glide slope is flown at where a route joins it at
  // this distance from the threshold, and the turn radius that speed needs at
  // the nominal bank. Public because they are the whole of the derived
  // geometry and the tests check them directly.
  double seamSpeed(double joinDistance) const;
  double joinRadius(double joinDistance) const;

  // The energy the approach needs on a track of this length, and the half width
  // of the band around it. Both delegate to the terminal's own functions.
  double requiredEnergy(double trackLength) const;
  double bandHalfWidth(double trackLength) const;

  // The glide-slope energy band for a stated track length, as the pair every
  // consumer wants. Public so the live verdict can price the REMAINING track
  // each cycle with the same arithmetic the build used for the whole one.
  void glideBand(double trackLength, double &least, double &most) const;

  // How much GROUND TRACK the entry can cover getting from this speed down to
  // the terminal interface, at the two ends of the profile scale.
  //
  // This is the piece the route was missing and the owner found by asking a
  // question the planner answered wrongly: at Mach 7 and 30 km the vehicle
  // carries 257 km of energy height, and the glide slope prices even a 300 km
  // track at 110. Priced by the glide slope alone every state above about Mach
  // 3 is refused - which is the whole domain TAEM was just given. Measured
  // against flown entries, the real trajectory dissipates about one and a half
  // times what a 20 degree glide would over the same ground.
  //
  // So the route is priced in two pieces, joined where the project already
  // joins these two machines: at the terminal Mach. Above it the drag profile's own
  // range integral, which is the same function the deorbit burn is accepted
  // against; below it the glide slope.
  //
  // shortest is at the maximum profile scale - most drag, least ground covered
  // - and longest at the minimum.
  //
  // ALTITUDE ABOVE THE MEAN RADIUS, like build() and like Orbiter's
  // GetAltitude. It used to take a radius from the centre while build() next to
  // it took a height, and that difference of one planet radius between two
  // neighbouring entry points is exactly the confusion that made the planner
  // refuse every route above the interface until 2026-09-01. One convention now,
  // everywhere this class is entered.
  void entryRangeBand(double fromSpeed, double altitude, double &shortest,
                      double &longest) const;

 private:
  struct Approach {
    int end = 0;
    int side = 1;
    double thresholdX = 0.0, thresholdY = 0.0;
    double outX = 0.0, outY = 0.0;  // away from the runway along the approach
  };

  // One join circle: tangent to the axis of this approach at joinDistance from
  // its threshold, flown so that the vehicle leaves it pointing at the runway.
  void joinCircle(const Approach &a, double joinDistance, double &cx, double &cy,
                  double &radius, int &direction, double &exitX, double &exitY) const;

  // The entry band is passed in rather than looked up, because it depends only
  // on the speed and the radius and is therefore the same for every candidate.
  // Computing it inside the loop cost one footprint per candidate - three range
  // integrals of two hundred steps each, six hundred times over - which is tens
  // of milliseconds in a single frame. This project lost three flights to
  // exactly that shape of mistake on 2026-08-31; see the quiet-frame work.
  void addCandidates(const Approach &a, double joinDistance, double px, double py,
                     double hx, double hy, double speed, double energy, double shortest,
                     double longest, std::vector<Route> &out) const;

  bool ready_ = false;
  VehicleProfile vehicle_;
  GuidanceParams guidance_;
  guidance::DragProfile profile_;
  PlanetModel planet_;
  terminal::HacGeometry hac_;
  Approach approaches_[4];

  double lat0_ = 0.0, lon0_ = 0.0;
  double metresPerRadLat_ = 0.0, metresPerRadLon_ = 0.0;
  double elevation_ = 0.0;
  double gravity_ = 9.81;
};

}  // namespace plan
}  // namespace deorb

#endif

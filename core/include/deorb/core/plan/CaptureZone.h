// Where the entry is allowed to end.
//
// The handover to the terminal phase is not a point. It is a REGION: the set of
// states - ground position, height, speed and heading - from which the terminal
// machinery can reach the runway and land. It is a property of the runway, the
// vehicle and the limits, and it does not depend on where the vehicle currently
// is or on how it got there. Two vehicles at the same place on the same heading
// at the same speed are either both in it or both out of it.
//
// This exists because for a long time nothing stated where the entry must end.
// Handover fired on "speed low enough OR range short enough", and the speed
// branch fired wherever the vehicle happened to be: measured on the shipped
// scenarios, between 800 and 3000 km from the runway. The lateral channel had
// no destination either, so it swung the crossrange from +954 km to -932 km and
// 575 km of a 615 km undershoot turned out to be ground track flown sideways.
// A guidance law cannot steer to a place nobody named.
//
// WHAT THE WINDOW IS. For a ground position and a heading and a speed, the path
// onto the runway is built the way the vehicle would have to fly it: the
// fitting arc on the turn circle of THIS speed, the tangent common to that
// circle and the alignment cone, the cone arc round to the rollout point, and
// the final straight. Eight candidates - two turn directions, two cone sides,
// two runway ends - and the cheapest is the track. The reference energy at that
// track, plus and minus the corridor the speedbrake can still spend, is a band
// of heights; intersecting it with the heights where the dynamic pressure is
// inside the vehicle's limits gives the window. An empty window means the state
// is not in the zone at any height.
//
// WHAT IS DELIBERATELY LEFT OUT, by the project owner's decision of 2026-08-30,
// and may change later: the S-turn's capacity, the load factor limit inside the
// fitting turn, and wind. Also stated rather than hidden: the fitting arc is
// priced at the reference slope, which is slightly optimistic because a banked
// descent is steeper by 1/cos(bank) on the drag term; the whole arc is flown at
// the slice speed, which a fixed-speed slice cannot avoid; and the cone is
// priced as a circle of constant radius rather than as the spiral the terminal
// phase actually opens, which understates a 98 degree cone arc by 605 m out of
// a 152.6 km path.

#ifndef DEORB_CORE_PLAN_CAPTUREZONE_H
#define DEORB_CORE_PLAN_CAPTUREZONE_H

#include "deorb/core/Types.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/core/nav/Runway.h"
#include "deorb/core/plan/CaptureWindow.h"
#include "deorb/core/terminal/HacGeometry.h"

namespace deorb {
namespace plan {

class CaptureZone {
 public:
  void configure(const VehicleProfile &profile, const PlanetModel &planet,
                 const terminal::HacGeometry &hac, const nav::Runway &runway);

  bool ready() const { return ready_; }

  // The window at a ground position, for a vehicle there on this heading at
  // this ground speed.
  //
  // preferredEnd names a threshold the answer must use, or -1 for any. It is
  // there because a pilot who names a runway has named an END - 33 and 15 face
  // opposite ways - and is entitled to keep it. They have not chosen which side
  // of the alignment cone to fly, and that choice must never go with it: the
  // side is worth tens of kilometres of path and is the terminal phase's only
  // real lever against arriving with too much energy. ApproachSelector states
  // the same rule and records the landing that was lost by breaking it.
  //
  // For a membership test leave it at -1: at handover the terminal phase makes
  // its own selection, so the question there is whether ANY approach works.
  CaptureWindow windowAt(double lat, double lon, double heading, double speed,
                         int preferredEnd = -1) const;

  // Membership: is this whole state inside the zone. altitude is above the mean
  // radius, the same reference VehicleState uses.
  bool contains(double lat, double lon, double heading, double speed, double altitude) const;

  // The heights at which the dynamic pressure at this speed is inside the
  // vehicle's limits. The floor is the measured controllability limit and the
  // ceiling is the airframe's own structural one; at 700 m/s the pair is
  // 2 m and 31470 m, and it is the floor that caps the zone from above.
  void pressureBand(double speed, double &lowest, double &highest) const;

  // The place to steer at, from where the vehicle is now.
  //
  // The circularity - the window needs a heading, the heading depends on where
  // the aim is - dissolves without iteration: every candidate cell is evaluated
  // with ITS OWN heading, the bearing AT that cell of the great circle from the
  // vehicle to it. The map is then a function of the vehicle's position, which
  // is the right question: where can we go from here and land.
  //
  // Two criteria, in order, and the second one is not decoration. The widest
  // window is not one cell but a ridge: the window is widest where the energy
  // the corridor reaches equals what the pressure floor allows, which is a
  // curve of constant track, and MEASURED on the real 100 km state the eight
  // widest cells differ by 16 m of window out of 25618 while lying 150 km apart
  // along that curve. Choosing between them by scan order is choosing by
  // accident. So among the cells within kAimWidthTolerance of the widest, the
  // one nearest the vehicle wins - least ground track flown to reach it, which
  // is the same primary term the approach selection scores on. The rule is
  // stable where the bare maximum is not: at tolerances of 1, 5 and 10 per cent
  // the aim moves 9 km and its heading 0.1 degrees.
  //
  // halfExtent is the half width of the square of ground searched around the
  // runway [m]; cells is the number of samples along each side.
  // preferredEnd is honoured the way it is everywhere else: wanted, not
  // demanded. A caller wanting the fallback as well asks twice.
  CaptureAim bestAim(double vehicleLat, double vehicleLon, double speed,
                     double halfExtent = 450000.0, int cells = 301,
                     int preferredEnd = -1) const;

  // The turn radius a vehicle of this speed flies at the approach bank limit.
  double turnRadius(double speed) const;

 private:
  // One of the four approaches, in the local plane, precomputed at configure.
  struct Approach {
    int end = 0;
    int side = 1;
    double thresholdX = 0.0, thresholdY = 0.0;
    double outX = 0.0, outY = 0.0;  // away from the runway along the approach
    double rolloutX = 0.0, rolloutY = 0.0;
    double coneX = 0.0, coneY = 0.0;
    double coneRadial = 0.0;  // radial angle of the rollout point on the cone
    int coneDirection = 1;    // +1 anticlockwise
  };

  // The local east/north plane around the runway midpoint. Good to a few per
  // cent at the 450 km the search covers, which is far inside the corridor.
  void toPlane(double lat, double lon, double &x, double &y) const;
  void fromPlane(double x, double y, double &lat, double &lon) const;

  double heightForDensity(double density) const;

  VehicleProfile vehicle_;
  PlanetModel planet_;
  terminal::HacGeometry hac_;
  Approach approaches_[4];

  double lat0_ = 0.0, lon0_ = 0.0;
  double metresPerRadLat_ = 0.0;
  double metresPerRadLon_ = 0.0;
  double elevation_ = 0.0;
  double gravity_ = 9.81;
  bool ready_ = false;
};

}  // namespace plan
}  // namespace deorb

#endif  // DEORB_CORE_PLAN_CAPTUREZONE_H

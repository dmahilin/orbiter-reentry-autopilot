// Choosing which approach to fly.
//
// A runway has two ends and the heading alignment cone can sit on either side
// of the centreline, so there are four approaches to any runway. They are not
// equivalent: they differ in how far the vehicle has to fly, how much turning
// the alignment absorbs, and whether the landing is into wind or downwind.
//
// The choice is made against the energy corridor rather than against distance.
// The shortest approach is the wrong answer whenever the vehicle has energy to
// spare, because arriving with more energy than the approach can absorb is an
// overshoot and there is nothing left to spend it on. Equally, the approach
// that exactly matches the energy available today is a poor choice, because it
// leaves no margin for the first gust.
//
// So the target is not "reach the runway" but "arrive a little high, inside a
// corridor, into wind if the corridor allows it". Being high is recoverable
// with speedbrake and turning; being low is not recoverable at all.
//
// The selection is re-evaluated in flight. TM-104744 records that the Shuttle
// re-initialises its terminal guidance whenever the opposite end of the runway
// or a new runway is selected, so redesignation late in the descent is part of
// the flown design rather than a luxury.

#ifndef DEORB_CORE_TERMINAL_APPROACHSELECTOR_H
#define DEORB_CORE_TERMINAL_APPROACHSELECTOR_H

#include <string>
#include <vector>

#include "deorb/core/Types.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/core/nav/Runway.h"
#include "deorb/core/nav/Wind.h"

namespace deorb {
namespace terminal {

// The alignment path, shared by the selector and the terminal guidance so both
// are talking about the same circle.
struct HacGeometry {
  double radius = 0.0;         // at rollout [m]
  double radiusGain = 0.0;     // opening of the spiral per radian of turn [m]
  double finalDistance = 0.0;  // threshold to the alignment tangency point [m]
  double outerGlideSlope = 0.0;
  double innerGlideSlope = 0.0;
  double flareAltitude = 0.0;
  double approachSpeed = 0.0;
};

// Ground track range from a position to the runway the long way: to the
// alignment spiral, around it, and down final. This is the quantity every
// terminal reference is a function of, and using straight line distance
// instead makes them all wrong by the length of the turn.
double groundTrackRange(const Target &target, int hacSide, const HacGeometry &hac,
                        double lat, double lon, double planetRadius, double &turnAngle,
                        double &turnRadius);

// Reference altitude at a ground track range, the two-segment glide slope.
double glideSlopeAltitude(const HacGeometry &hac, double range);

struct ApproachOption {
  int runwayEnd = 0;  // which threshold to land on
  int hacSide = 1;    // +1 places the alignment circle right of the centreline
  Target target;

  double requiredRange = 0.0;  // ground track to the runway [m]
  double turnAngle = 0.0;      // alignment turn to fly [rad]
  double headwind = 0.0;       // along the landing direction, positive into wind [m/s]
  double crosswind = 0.0;      // magnitude [m/s]

  double requiredEnergy = 0.0;  // energy over weight this approach needs [m]
  double energyMargin = 0.0;    // available minus required [m]
  double corridorHalfWidth = 0.0;

  double cost = 0.0;
  bool feasible = false;
  const char *rejection = "";
};

class ApproachSelector {
 public:
  void configure(const VehicleProfile &profile, const PlanetModel &planet,
                 const HacGeometry &hac);

  // Evaluates all four approaches to the runway and returns the best. When
  // options is given it receives every candidate with its scoring, which is
  // what the MFD shows and what makes a surprising choice explicable.
  ApproachOption select(const nav::Runway &runway, const VehicleState &state,
                        const nav::WindModel &wind,
                        std::vector<ApproachOption> *options = nullptr) const;

  // One candidate, scored. Public so a pilot override can be shown the
  // consequences of the choice it is overriding.
  ApproachOption evaluate(const nav::Runway &runway, int end, int hacSide,
                          const VehicleState &state, const nav::WindModel &wind) const;

 private:
  VehicleProfile vehicle_;
  PlanetModel planet_;
  HacGeometry hac_;
};

}  // namespace terminal
}  // namespace deorb

#endif  // DEORB_CORE_TERMINAL_APPROACHSELECTOR_H

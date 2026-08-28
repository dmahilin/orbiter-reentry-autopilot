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

#include <vector>

#include "deorb/core/Types.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/core/nav/Runway.h"
#include "deorb/core/nav/Wind.h"
#include "deorb/core/terminal/HacGeometry.h"

namespace deorb {
namespace terminal {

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

  // Whether the ENTRY can still deliver this approach at all, which is a
  // different question from feasible and a harder one. feasible is the terminal
  // phase's own judgement about energy once it has the vehicle; reachable says
  // the entry guidance can put the vehicle there in the first place, and an
  // approach that fails it cannot be argued back.
  bool reachable = true;

  const char *rejection = "";
};

class ApproachSelector {
 public:
  void configure(const VehicleProfile &profile, const PlanetModel &planet,
                 const HacGeometry &hac);

  // Evaluates the approaches to the runway and returns the best. When options
  // is given it receives every candidate with its scoring, which is what the
  // MFD shows and what makes a surprising choice explicable.
  //
  // preferredEnd is a PREFERENCE and not a restriction: 0 or 1 for the threshold
  // the pilot named, -1 for no preference. All four approaches are always
  // evaluated; the preferred end wins only among the ones that are FEASIBLE.
  //
  // A pilot who names a runway has named an END - 33 and 15 face opposite ways -
  // and is entitled to keep it when it can be flown. They have not chosen which
  // side of the alignment cone to fly, and that choice must never go with it:
  // the side is worth tens of kilometres of path and it is the terminal phase's
  // only real lever against arriving with too much energy.
  //
  // Losing it cost a landing. On the Habana deorbit of 2026-08-28 a pinned end
  // switched the selection off entirely - hac_side, rwy_end and appr_cost all
  // read zero for the whole flight - and the one approach left was the shortest
  // of the four, straight in. The vehicle arrived with 29.4 km of surplus energy
  // height against a 76.9 km path, could not spend it, overflew the threshold
  // and went into the ground 10 km short of the runway.
  //
  // And the preference yields entirely when the named end offers nothing
  // flyable. Landing the other way round is a disappointment; not landing is
  // not. The pilot's instruction is honoured wherever it can be, and the
  // recording says which approach was taken and why.
  // reachable, when given, is four flags indexed by optionIndex() saying which
  // approaches the entry guidance can still deliver. It is a HARDER constraint
  // than feasible and outranks it: an approach the vehicle cannot be flown to
  // is not a candidate, whatever the terminal phase would think of it on
  // arrival. Null means the question has not been asked and all four stand.
  ApproachOption select(const nav::Runway &runway, const VehicleState &state,
                        const nav::WindModel &wind,
                        std::vector<ApproachOption> *options = nullptr,
                        int preferredEnd = -1,
                        const bool *reachable = nullptr) const;

  // The four approaches in a fixed order, so a caller can keep its own state
  // per approach across cycles without having to match them up by value.
  static int optionIndex(int end, int hacSide) { return end * 2 + (hacSide > 0 ? 1 : 0); }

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

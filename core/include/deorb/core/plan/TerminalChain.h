#pragma once

#include <vector>

#include "deorb/core/Types.h"
#include "deorb/core/nav/Runway.h"
#include "deorb/core/plan/Boundary.h"
#include "deorb/core/plan/Constraints.h"
#include "deorb/core/terminal/HacGeometry.h"

namespace deorb {
namespace plan {

// The terminal segment of the plan, in flown order.
struct TerminalChain {
  std::vector<BoundaryState> boundaries;
  bool closed = false;
  Margin refusal;
};

// Builds it backwards from wheel stop.
//
// Backwards because wheel stop is the only end of the flight whose state is
// known without reference to anything else - stopped, on the runway - and every
// other boundary is then whatever the segment after it requires on arrival.
// Forwards, each segment would have to guess what the next one wanted, which is
// precisely how the present code arrived at a handover the two phases disagree
// about by 33.9 km.
//
// It takes no VehicleState. That is not an accident of this function: the
// terminal area's own configure() takes none either, so it has always been a
// planner that happened to be stored inside a controller.
//
// decel is the mean deceleration on the runway, which sets where wheel stop is.
// Measured on the Habana landing of 2026-08-28: 129 m/s to a stop in 890 m, a
// mean of 9.40 m/s2. Zero puts wheel stop one metre past touchdown, which keeps
// the chain ordered and describes nothing.
// interfaceRange is where the terminal phase TAKES OVER, measured along the
// ground track it will actually fly - the straight leg to the alignment cone,
// the cone itself, and the final straight. It is not finalDistance, which is
// only the last of those three and is where the cone meets the centreline.
//
// It has to be passed in because it depends on the approach chosen, and the
// approach is the caller's business: the four approaches at Habana differ by
// 51 km of ground track from the same position. Zero or anything below
// finalDistance falls back to finalDistance, which describes a vehicle already
// lined up on the runway and is the right answer only for that case.
//
// This is the join. Both chains already knew this number - buildEntryChain is
// integrated backwards to it and buildFlightPlan computes it - and neither
// stated it, so the plan had a boundary at 14 km, a boundary at 2091 km, and
// nothing at all in the 2076 km between them.
TerminalChain buildTerminalChain(const terminal::HacGeometry &hac, const PlanetModel &planet,
                                 double decel, double interfaceRange = 0.0);

// How much longer the ground track around the alignment cone is than the
// straight line to the threshold, for one approach.
//
// This is the quantity TaemTerminal::consumedRangeFrom stands a constant in
// for. It subtracts pi times the mean spiral radius - 21046 m on the Habana
// geometry - for all four approaches alike, and the four real values at that
// flight's handover were 52 m, 0 m, 50955 m and 49243 m. A single number
// standing in for a quantity that spans 51 km at one instant is not an
// approximation of it, it is a different quantity, and which value it takes is
// exactly the approach choice.
double approachDetour(const nav::Runway &runway, int end, int hacSide,
                      const terminal::HacGeometry &hac, double lat, double lon,
                      double planetRadius, double &turnAngle);

}  // namespace plan
}  // namespace deorb

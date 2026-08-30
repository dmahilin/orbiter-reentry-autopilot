#pragma once

#include "deorb/core/Types.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/core/guidance/DragProfile.h"
#include "deorb/core/nav/Runway.h"
#include "deorb/core/plan/FlightPlan.h"
#include "deorb/core/terminal/HacGeometry.h"

namespace deorb {
namespace plan {

// Everything a plan is built from.
//
// Nothing in this says "on orbit". That is the point: the same call answers
// "from this orbit, can I land" and "from here at Mach 3, can I still land",
// and those have to be one function or they will disagree. The gate that
// already exists - no plan, no burn - and the replanning that is meant to come
// later are the same machinery invoked at two different moments.
//
// It also makes the planner testable at all. Half of this project's testing
// starts at the entry interface and never flies a burn, and the shipped short
// scenario begins at forty kilometres; a planner that only accepted an orbital
// state could not be exercised by either.
struct PlanRequest {
  VehicleState state;
  PlanetModel planet;
  VehicleProfile vehicle;

  // The alignment geometry, as the terminal strategy computes it. Passed in
  // rather than derived here because TaemTerminal::configure already produces
  // it from the profile and the planet alone - it takes no vehicle state - so
  // recomputing it would be a second implementation of the same arithmetic.
  terminal::HacGeometry hac;

  // The reference profile, configured and set to the flight condition the plan
  // is for. Taken by value at the call site so that planning never disturbs the
  // profile the vehicle is flying.
  guidance::DragProfile reference;

  nav::Runway runway;

  // The approach. Both must be given: a plan is for one approach, and the
  // ground track that every range in it is measured along depends on which.
  // Choosing between them is the caller's business, and it moves into the
  // entry in a later step.
  int runwayEnd = -1;
  int hacSide = 0;

  // Mean deceleration on the runway, which places wheel stop. Measured at
  // 9.40 m/s2 on the Habana landing of 2026-08-28.
  double rolloutDecel = 9.40;

  // Lateral offset the plan should deliver at the terminal interface, signed.
  double crossrangeTarget = 0.0;

  // How much ground the aim search covers, and how finely.
  //
  // Exposed because the search is the expensive part of planning and its cost
  // is quadratic in the count: MEASURED at 574 ms for 301 cells over +-450 km,
  // against 6.3 us for the single membership test the guidance runs each cycle.
  // The defaults are the resolution the zone was validated at, 3 km a cell.
  // A caller that plans often, or on a slower machine, buys speed by coarsening
  // here and pays for it in where the aim lands.
  double aimSearchHalfExtent = 450000.0;  // [m]
  int aimSearchCells = 301;
};

// The whole chain, from wherever the request's state is to wheel stop.
//
// The segments the state has already passed are absent rather than zeroed, so
// a plan made at Mach 3 and a plan made on orbit agree exactly about every
// boundary they share. That agreement is the property worth testing: if it
// fails, the planner is a function of when it was asked rather than of what it
// was asked about.
//
// Named buildFlightPlan rather than plan, because a function called plan
// inside a namespace called plan is ambiguous at every call site that has both
// in scope - which is every call site.
FlightPlan buildFlightPlan(const PlanRequest &request);

}  // namespace plan
}  // namespace deorb

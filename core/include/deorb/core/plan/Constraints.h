#pragma once

#include <vector>

#include "deorb/core/Types.h"
#include "deorb/core/VehicleProfile.h"

namespace deorb {
namespace plan {

// One limit, and how far the vehicle is from it.
//
// The margin is SIGNED and it is the whole point. A boolean answer to "is this
// state legal" tells a planner that it failed and nothing about how to succeed,
// and tells a pilot nothing at all. A margin says which way to move and by how
// much, and it is the same number whether it is being used to reject a
// trajectory before the burn or to name a concession in flight.
//
// Sign convention: positive means inside the limit by that amount, negative
// means past it by that amount, and the units are the units of the quantity.
// For an upper limit the margin is limit - value; for a lower limit it is
// value - limit. A reader never has to know which kind a constraint is to know
// whether it is satisfied.
struct Margin {
  const char *name = "";
  const char *units = "";
  double value = 0.0;
  double limit = 0.0;
  double margin = 0.0;
  bool stated = false;  // false when the profile does not give this limit

  bool violated() const { return stated && margin < 0.0; }

  // How close this is to its own limit, as a fraction of that limit, so that
  // margins in different units can be compared at all.
  double tightness() const;
};

// Every limit the specification lists, evaluated at one state.
//
// Constraints that the profile does not state come back with stated = false
// rather than being silently omitted, so a caller can tell "inside the limit"
// from "there is no limit" - which is exactly the distinction that let
// max_wing_load sit in the profile for weeks, required by the loader, asserted
// by two tests, and used by no computation anywhere.
struct Corridor {
  std::vector<Margin> limits;

  // The tightest one, by margin, among those that are stated. Returns a
  // default-constructed Margin when nothing is stated at all.
  Margin binding() const;

  // True when every stated limit is satisfied.
  bool satisfied() const;

  // The first violated limit, or a default-constructed Margin. A planner
  // refusing a trajectory reports this one, because a refusal that does not
  // name a constraint and a number cannot be acted on.
  Margin firstViolation() const;
};

// The corridor at one state.
//
// commandedAoa is passed separately from the state because the high-alpha
// dynamic pressure ceiling is a limit on an ATTITUDE the guidance intends to
// hold, not on one the vehicle happens to be at. A vehicle passing through
// forty degrees on its way somewhere else is not being asked to hold it.
Corridor check(const VehicleProfile &vehicle, const PlanetModel &planet,
               const VehicleState &state, double commandedAoa);

}  // namespace plan
}  // namespace deorb

#include "deorb/core/plan/Constraints.h"

#include <cmath>

namespace deorb {
namespace plan {

namespace {

Margin upper(const char *name, const char *units, double value, double limit) {
  Margin m;
  m.name = name;
  m.units = units;
  m.value = value;
  m.limit = limit;
  m.margin = limit - value;
  m.stated = limit > 0.0;
  return m;
}

Margin lower(const char *name, const char *units, double value, double limit, bool stated) {
  Margin m;
  m.name = name;
  m.units = units;
  m.value = value;
  m.limit = limit;
  m.margin = value - limit;
  m.stated = stated;
  return m;
}

}  // namespace

double Margin::tightness() const {
  // A fraction of the limit's own size, because the margins are not
  // commensurable: this corridor holds pascals, newtons per square metre and
  // load factors at once, and the smallest NUMBER among them is meaningless.
  //
  // The first version of this compared them raw and reported the load factor as
  // the binding constraint on a state that was fifty pascals above the stall
  // floor, because 2.36 is less than 50.
  const double scale = std::fabs(limit) > 1e-9 ? std::fabs(limit)
                                               : (std::fabs(value) > 1e-9 ? std::fabs(value) : 1.0);
  return margin / scale;
}

Margin Corridor::binding() const {
  Margin best;
  bool have = false;
  for (const Margin &m : limits) {
    if (!m.stated) continue;
    if (!have || m.tightness() < best.tightness()) {
      best = m;
      have = true;
    }
  }
  return best;
}

bool Corridor::satisfied() const {
  for (const Margin &m : limits) {
    if (m.violated()) return false;
  }
  return true;
}

Margin Corridor::firstViolation() const {
  for (const Margin &m : limits) {
    if (m.violated()) return m;
  }
  return Margin{};
}

Corridor check(const VehicleProfile &vehicle, const PlanetModel &planet,
               const VehicleState &state, double commandedAoa) {
  Corridor c;

  const double g0 = planet.meanRadius > 0.0
                        ? planet.mu / (planet.meanRadius * planet.meanRadius)
                        : 9.81;

  // Structural, from the vessel's own damage model. DeltaGlider.cpp:571 fails
  // the vehicle outside WINGLOAD_MIN..MAX or above DYNP_MAX, so these three are
  // not design choices at all - they are the simulator's.
  c.limits.push_back(
      upper("max dynamic pressure", "Pa", state.dynPressure, vehicle.maxDynPressure));

  const double wingLoad =
      vehicle.referenceArea > 0.0
          ? state.dynPressure * vehicle.aero.lift(state.mach, state.aoa)
          : 0.0;
  c.limits.push_back(upper("max wing load", "N/m2", wingLoad, vehicle.maxWingLoad));
  c.limits.push_back(lower("min wing load", "N/m2", wingLoad, vehicle.minWingLoad,
                           vehicle.minWingLoad < 0.0));

  // Design, chosen by the project rather than by the vessel, and both stated as
  // load factors because that is what an instrument reads: n = L/W, one in
  // level flight, zero with the wing unloaded.
  const double weight = state.mass * g0;
  const double loadFactor = weight > 0.0 ? wingLoad * vehicle.referenceArea / weight : 0.0;
  c.limits.push_back(upper("max load factor", "g", loadFactor, vehicle.maxLoadFactor));
  c.limits.push_back(
      lower("min load factor", "g", loadFactor, vehicle.minLoadFactor, vehicle.minLoadFactor < 0.0));

  // The lower edge of the corridor: below this the wing cannot carry the
  // vehicle and the surfaces have no authority. A stated floor, not the one
  // computed from the lift peak and the bank - that one belongs to the terminal
  // phase and moves with the manoeuvre; this one is what the plan may not route
  // through at all.
  c.limits.push_back(
      lower("min dynamic pressure", "Pa", state.dynPressure, vehicle.minDynPressure,
            vehicle.minDynPressure > 0.0));

  // And the upper edge, which exists only while a high attitude is being HELD.
  //
  // Measured, and it is a controllability limit rather than a thermal one: this
  // is the dynamic pressure above which the jets and the elevator together stop
  // being able to hold the entry attitude. It has no meaning at a low angle of
  // attack, so it is not stated there rather than being stated and satisfied.
  const bool holdingHighAlpha =
      vehicle.entryAoa > 0.0 && commandedAoa >= 0.5 * vehicle.entryAoa;
  Margin hold = upper("hold at entry attitude", "Pa", state.dynPressure, vehicle.holdDynPressure);
  hold.stated = hold.stated && holdingHighAlpha;
  c.limits.push_back(hold);

  return c;
}

}  // namespace plan
}  // namespace deorb

// Deorbit burn targeting.
//
// Answers one question: when should the vehicle burn, and by how much, so that
// it crosses the entry interface somewhere the entry guidance can fly from.
//
// What counts as "somewhere it can fly from" is not invented here. It comes
// from the reference drag profile as a range window and a crossrange bound, and
// the burn only has to land inside that window. The entry guidance takes out
// the rest, which is why the burn does not need to null the plane error.
//
// The planet turns under the trajectory during the burn, the coast and the
// entry. That is handled by construction rather than by a correction: the
// search propagates in the inertial frame and converts back to the planet-fixed
// frame using the total elapsed time, so the runway is wherever it has actually
// rotated to by arrival.

#ifndef DEORB_CORE_DEORBIT_DEORBITSOLVER_H
#define DEORB_CORE_DEORBIT_DEORBITSOLVER_H

#include "deorb/core/Types.h"
#include "deorb/core/nav/Kepler.h"

namespace deorb {
namespace deorbit {

struct Problem {
  PlanetModel planet;
  Target target;

  double entryAltitude = 0.0;  // where the entry guidance takes over [m]

  // The acceptance window, from the entry guidance's own footprint.
  double desiredRange = 0.0;   // ground range from entry interface to the site [m]
  double minRange = 0.0;
  double maxRange = 0.0;
  double maxCrossrange = 0.0;

  double maxDeltaV = 0.0;      // what the vehicle can actually spend [m/s]
  double searchHorizon = 0.0;  // how far ahead to look for an ignition point [s]

  // Mean acceleration during the burn, used only to move ignition half a burn
  // duration earlier so a finite burn has the same effect as the impulse the
  // search assumes. Zero treats the burn as instantaneous.
  double burnAcceleration = 0.0;  // [m/s^2]
};

struct Solution {
  bool valid = false;
  const char *failure = "";

  double timeToIgnition = 0.0;  // from now [s]
  double deltaV = 0.0;          // retrograde [m/s]
  double burnDuration = 0.0;    // [s], zero if burnAcceleration was not given

  double timeToEntry = 0.0;  // from now to the entry interface [s]
  double entryLat = 0.0;
  double entryLon = 0.0;
  double entrySpeed = 0.0;  // planet-relative at the interface [m/s]
  double entryFpa = 0.0;    // [rad], negative descending
  double entryHeading = 0.0;

  double entryRange = 0.0;       // ground range from the interface to the site [m]
  double entryCrossrange = 0.0;  // signed, positive means the site lies right [m]
};

// Solves for the ignition time and retrograde delta-v. The state is
// planet-fixed, as everything in core is.
Solution solve(const nav::StateVector &fixedState, const Problem &problem);

// Evaluates one candidate burn without searching, which is what the MFD needs
// to show the consequences of a manual override and what the tests use to check
// the search found the best answer rather than merely an answer.
Solution evaluate(const nav::StateVector &fixedState, const Problem &problem,
                  double timeToIgnition, double deltaV);

}  // namespace deorbit
}  // namespace deorb

#endif  // DEORB_CORE_DEORBIT_DEORBITSOLVER_H

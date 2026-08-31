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

#include <vector>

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

  // How steeply the entry interface may be crossed.
  //
  // The solver used to report the flight path angle and never test it, so the
  // angle was whatever fell out of hitting the range: on the 400 km flight of
  // 2026-08-25 that was minus 3.32 degrees against the Shuttle's one, and the
  // consequence arrived twenty-six minutes later. A steep interface builds
  // density faster than the drag loop can answer, the dynamic pressure
  // overshoots the reference by half, and it passes the pressure at which this
  // vehicle can no longer hold its entry attitude. The vehicle then loses the
  // attitude and the entry with it.
  //
  // Range is bought with the TIMING of the ignition, not with the size of the
  // burn. Constraining the angle removes the ignition points that would buy it
  // the wrong way, which is what the constraint is for.
  //
  // Both bounds are negative and steepest is the more negative. Zero for either
  // disables that side.
  double steepestEntryFpa = 0.0;  // [rad], reject anything steeper
  double shallowestEntryFpa = 0.0;  // [rad], reject anything shallower

  double maxDeltaV = 0.0;      // what the vehicle can actually spend [m/s]

  // The vehicle, as the capture corridor needs it: how much air the entry
  // attitude presents per kilogram, and how much load the airframe may take.
  //
  // dragAreaOverMass is S*CD/m at the entry attitude and hypersonic Mach;
  // aeroAreaOverMass is S*sqrt(CD^2+CL^2)/m, which is what the load factor
  // scales with. Zero for either disables the corridor and the solver falls
  // back to targeting the footprint's nominal range - kept only for tools that
  // replay old problems, because that law is how a vehicle got parked on the
  // corridor's edge and skipped out.
  double dragAreaOverMass = 0.0;  // [m^2/kg]
  double aeroAreaOverMass = 0.0;  // [m^2/kg]
  double maxLoadFactor = 0.0;     // [g]

  // Safety factor on the pass-energy model. CANDIDATE, calibrated against the
  // one flown pass there is: on the SLF deorbit of 2026-08-31 the model
  // overestimates the energy a pass removes by 1.42 (8.64e5 J/kg along the
  // Kepler arc against 6.09e5 measured from the apogee drop), because the real
  // trajectory decelerates as it descends and the arc does not. Two covers
  // that with room, and the energy removed grows so steeply with depth - about
  // a factor 2.3 per five kilometres - that the whole margin costs only a few
  // kilometres of perigee.
  double captureMargin = 2.0;
  // searchHorizon was removed on 2026-08-27. It was read once, in
  // DeorbitSolver.cpp, behind a fallback to the orbital period, and written by
  // nobody - not the autopilot, not the harness, not a test - so the solver
  // always took the fallback. The comment beside that read explains why the
  // period is the right horizon: the geometry repeats after one, so a longer
  // window finds the same answers a revolution later and a shorter one can miss
  // the only opportunity there is. A knob whose every setting other than its
  // default is worse, that nothing sets, is not configuration.

  // Earliest ignition the search may propose, counted from now.
  //
  // The vehicle is pointing wherever it was pointing when the autopilot was
  // engaged, and a deorbit burn is retrograde. Nothing can ignite until the
  // vehicle has turned, so an ignition point earlier than the turn takes is not
  // a solution, it is a solution the vehicle will miss.
  double minLeadTime = 0.0;  // [s]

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

  // The capture corridor this burn was aimed into, and where in it the burn
  // landed. All altitudes above the mean radius; zero when the corridor
  // machinery was disabled.
  double perigeeAltitude = 0.0;   // osculating, after the burn [m]
  double corridorCaptureAlt = 0.0;  // shallowest perigee that still captures [m]
  double corridorLoadAlt = 0.0;     // deepest perigee the load limit allows [m]
  double passEnergyModel = 0.0;     // what the model says one pass removes [J/kg]
  double passEnergyNeeded = 0.0;    // what capture requires, before the margin [J/kg]

  // Whether the site is in front of the vehicle at the interface.
  //
  // A great-circle range is a distance and says nothing about direction, so a
  // trajectory that overflies the runway and only then descends to the
  // interface reports the same range as one that arrives short of it. The
  // entry guidance cannot fly backwards, so the two are not interchangeable
  // and the difference has to be carried rather than inferred.
  bool siteAhead = false;
};

// Every ignition point the search looked at, and what it made of it. Optional,
// and collected only when asked for.
//
// "No ignition point reaches the acceptance window" is true but useless: it
// does not say whether the burn was too small, the window too narrow, or the
// plane wrong, and those want three different fixes. The search already knows
// which, so it can say so instead of being asked to run again under a debugger.
struct Sample {
  double timeToIgnition = 0.0;
  bool solved = false;         // the velocity bisection converged
  const char *rejected = "";   // why the search discarded it, empty if kept
  Solution candidate;
};

// The energy one atmospheric pass removes per unit mass, along the unperturbed
// Kepler arc, and the corridor of perigee depths a burn may aim into. Public
// because the tests pin them to the one flown pass there is, and because the
// probe tool prints them; the documentation of both lives at the definitions.
double passEnergyRemoved(const PlanetModel &planet, double perigeeRadius,
                         double apoapsisRadius, double dragAreaOverMass);

struct Corridor {
  double captureAlt = 0.0;  // shallowest perigee that still captures [m]
  double loadAlt = 0.0;     // deepest perigee the load limit allows [m]
  bool valid = false;
};

Corridor captureCorridor(const Problem &problem, double apoapsisRadius);

// Solves for the ignition time and retrograde delta-v. The state is
// planet-fixed, as everything in core is.
Solution solve(const nav::StateVector &fixedState, const Problem &problem,
               std::vector<Sample> *samples = nullptr);

// Evaluates one candidate burn without searching, which is what the MFD needs
// to show the consequences of a manual override and what the tests use to check
// the search found the best answer rather than merely an answer.
Solution evaluate(const nav::StateVector &fixedState, const Problem &problem,
                  double timeToIgnition, double deltaV);

}  // namespace deorbit
}  // namespace deorb

#endif  // DEORB_CORE_DEORBIT_DEORBITSOLVER_H

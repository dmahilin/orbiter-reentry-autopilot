// Two-body orbital mechanics.
//
// Needed by deorbit targeting, which has to answer "if I burn here by this
// much, where and how steeply do I cross the entry interface, and how far is
// that from the runway". Answering it requires propagating a coast arc, and a
// coast arc above the atmosphere is two-body to well inside the accuracy the
// entry guidance can absorb.
//
// Frames. Everything in core is planet-fixed, which rotates and is therefore
// useless for Kepler propagation. These functions work in a planet-centred
// inertial frame defined to coincide with the planet-fixed frame at the epoch
// of the call. toInertial and toFixed convert, and both need the elapsed time
// since that epoch so the planet's rotation can be undone.

#ifndef DEORB_CORE_NAV_KEPLER_H
#define DEORB_CORE_NAV_KEPLER_H

#include "deorb/core/Types.h"

namespace deorb {
namespace nav {

struct StateVector {
  Vec3 position;
  Vec3 velocity;
};

struct OrbitalElements {
  double semiMajorAxis = 0.0;  // [m], negative on a hyperbolic orbit
  double eccentricity = 0.0;
  double inclination = 0.0;    // [rad]
  double raan = 0.0;           // right ascension of the ascending node [rad]
  double argPeriapsis = 0.0;   // [rad]
  double trueAnomaly = 0.0;    // [rad]
  double period = 0.0;         // [s], zero unless the orbit is closed
  bool valid = false;
};

// Converts between the rotating planet-fixed frame and the inertial frame that
// coincided with it elapsed seconds ago. Rotation is about the z axis by
// construction of the planet-fixed frame.
StateVector toInertial(const StateVector &fixed, const PlanetModel &planet, double elapsed);
StateVector toFixed(const StateVector &inertial, const PlanetModel &planet, double elapsed);

OrbitalElements elementsFromState(const StateVector &state, double mu);
StateVector stateFromElements(const OrbitalElements &elements, double mu);

// Orbital radius at a true anomaly.
double radiusAtTrueAnomaly(const OrbitalElements &elements, double trueAnomaly);

// True anomaly at which the orbit passes through the given radius. descending
// selects the leg after apoapsis. Returns false when the orbit never reaches
// that radius, which is the normal answer for "does this orbit hit the entry
// interface" before the burn.
bool trueAnomalyAtRadius(const OrbitalElements &elements, double radius, bool descending,
                         double &trueAnomaly);

// Time to coast from one true anomaly to another, always forward in time.
// Elliptical orbits only; returns a negative value if the elements are not
// usable.
double timeOfFlight(const OrbitalElements &elements, double fromTrueAnomaly,
                    double toTrueAnomaly, double mu);

// Two-body propagation of an inertial state by dt seconds.
StateVector propagate(const StateVector &state, double mu, double dt);

}  // namespace nav
}  // namespace deorb

#endif  // DEORB_CORE_NAV_KEPLER_H

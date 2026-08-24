// Guidance phase sequence, following the Shuttle entry guidance design
// (Harpold and Graves, 1979). Deorbit burn is out of v1 scope and has no
// enumerator; adding one later must not renumber the entry phases, so keep
// new values at the end.

#ifndef DEORB_CORE_PHASE_H
#define DEORB_CORE_PHASE_H

namespace deorb {

enum class Phase {
  Standby,             // armed, waiting for the entry interface
  Preentry,            // attitude only, open loop, until drag builds up
  TemperatureControl,  // drag reference quadratic in velocity
  EquilibriumGlide,    // constant flight path angle
  ConstantDrag,        // constant drag acceleration
  Transition,          // drag linear in energy, down to the TAEM interface
  Taem,                // energy, dynamic pressure and ground track
  Approach,            // glide slope, then airspeed, then sink rate
  Rollout,             // centreline and deceleration
  Complete,            // wheel stop
  Aborted              // guidance gave up; controls released to the pilot
};

// Short label for the MFD and for telemetry. Never localised: log output and
// CSV columns stay in English.
const char *phaseName(Phase phase);

// True while the entry guidance strategy owns the vehicle. Taem and later
// belong to the terminal strategy.
bool isEntryPhase(Phase phase);

}  // namespace deorb

#endif  // DEORB_CORE_PHASE_H

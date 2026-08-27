// Guidance phase sequence, following the Shuttle entry guidance design
// (Harpold and Graves, 1979), with the deorbit burn ahead of it.
//
// New values go at the end so nothing that was written down against the entry
// phases has to be renumbered.

#ifndef DEORB_CORE_PHASE_H
#define DEORB_CORE_PHASE_H

namespace deorb {

enum class Phase {
  Standby,             // armed, waiting for the entry interface
  Preentry,            // attitude only, open loop, until drag builds up
  TemperatureControl,  // drag reference quadratic in velocity
  EquilibriumGlide,    // constant flight path angle
  // NOT IMPLEMENTED. Nothing assigns this. It is in the Shuttle phase sequence
  // this design follows, between equilibrium glide and transition, and it is
  // kept because the sequence is the specification: deleting the name would
  // quietly turn an unfinished phase into a phase nobody ever intended. The
  // drag profile currently runs equilibrium glide straight into transition.
  ConstantDrag,        // constant drag acceleration
  Transition,          // drag linear in energy, down to the TAEM interface
  Taem,                // energy, dynamic pressure and ground track
  Approach,            // glide slope, then airspeed, then sink rate
  Rollout,             // centreline and deceleration
  Complete,            // wheel stop
  // NOT IMPLEMENTED, and this one is a gap rather than a simplification.
  // Autopilot::update tests for it and would release the controls, but nothing
  // ever sets it, so the guidance has no way to give up. A vehicle outside any
  // corridor it can fly goes on being flown at the corridor instead of being
  // handed back. Naming what is missing is worth more than the name costing
  // nothing.
  Aborted,             // guidance gave up; controls released to the pilot

  // Ahead of the entry, and appended rather than placed first so that the
  // numbering of everything above is untouched.
  DeorbitCoast,        // solution found, holding attitude until ignition
  DeorbitBurn          // engine running, counting down the accumulated delta-v
};

// True while the deorbit burn owns the vehicle.
bool isDeorbitPhase(Phase phase);

// Short label for the MFD and for telemetry. Never localised: log output and
// CSV columns stay in English.
const char *phaseName(Phase phase);

// True while the entry guidance strategy owns the vehicle. Taem and later
// belong to the terminal strategy.
bool isEntryPhase(Phase phase);

}  // namespace deorb

#endif  // DEORB_CORE_PHASE_H

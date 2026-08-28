#pragma once

namespace deorb {
namespace plan {

// The links of the chain, in the order they are flown.
//
// These are the eleven the specification lists, and the enum exists so that a
// boundary is named rather than indexed: a plan that says "boundary 4" cannot
// be read, and a plan that says "the S-turn ends here" can.
enum class Milestone {
  Ignition,        // the burn starts
  BurnOut,         // the burn ends
  EntryInterface,  // the atmosphere starts doing something
  BrakingEnd,      // the high-alpha pass is over and the attitude comes down
  STurnStart,      // only present when the plan calls for one
  STurnEnd,
  CorridorEntry,   // the terminal area's energy corridor
  SlopeCapture,    // the glide slope is reached from above and held
  SlopeTransition, // steep to shallow
  Touchdown,
  WheelStop,
  Count
};

const char *milestoneName(Milestone m);

// Where the vehicle will be at one boundary, and what it is allowed to arrive
// with.
//
// The independent variable of the whole plan is rangeToGo along the ground
// track that will actually be flown - not time, not velocity, not energy.
//
// Time compounds: an error early is an error at every boundary after it, and
// the entry is not time-parameterised in the first place. Velocity dies on the
// final straight, where the vehicle holds about 200 m/s for tens of kilometres.
// Energy is monotone only until the flare. Range-to-go is monotone throughout,
// it is what the terminal area already regulates against, and groundTrackRange
// computes it from any position.
struct BoundaryState {
  Milestone milestone = Milestone::Count;

  double rangeToGo = 0.0;    // along the planned ground track [m]
  double time = 0.0;         // seconds from the plan's own epoch, for display
  double lat = 0.0;          // [rad]
  double lon = 0.0;          // [rad]
  double height = 0.0;       // above the runway [m]
  double speed = 0.0;        // atmosphere relative [m/s]
  double heading = 0.0;      // [rad]
  double crossTrack = 0.0;   // signed offset from the planned track [m]
  double energyHeight = 0.0; // height plus the velocity head [m]
  double dynPressure = 0.0;  // [Pa]
  double bank = 0.0;         // [rad]
  double aoa = 0.0;          // [rad]

  // What the NEXT segment can absorb. The band is the whole point of stating a
  // boundary at all: a handover that names a position and not an energy is the
  // defect this plan exists to remove.
  double minArrivalEnergy = 0.0;  // [m]
  double maxArrivalEnergy = 0.0;  // [m]

  // Which constraint set each end of that band, so a plan that refuses can say
  // what stopped it rather than only that it stopped.
  const char *bandSetBy = "";

  // False for a milestone this plan does not contain - an S-turn that is not
  // needed, or a burn on a plan that starts inside the atmosphere.
  bool stated = false;
};

}  // namespace plan
}  // namespace deorb

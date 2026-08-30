// Flight data recorder.
//
// Writes one row per simulation step while the autopilot is engaged, in exactly
// the column order the 3-DOF harness writes. That is the point of it: the same
// analysis tools then read a flight flown in Orbiter and a flight flown in the
// model, and the two can be laid side by side without a conversion step that
// would be one more place for them to disagree.
//
// It records more than the harness can, because Orbiter has something the model
// does not: real effectors. The commanded attitude and the achieved attitude
// are separate columns, and the difference between them is the whole reason for
// flying in the simulator at all.
//
// One file per vessel, in the Orbiter root. The current flight keeps the plain
// name so a tool or a habit can point at it; the nine before it shift down by
// one and keep numbered names.
//
// It used to overwrite on every engagement, on the argument that appending
// across flights makes the interesting one hard to find. True, and it cost more
// than it saved: twice on 2026-08-27 a recording was destroyed WHILE it was
// being analysed, once by a code audit reading a file a new session had just
// truncated underneath it and once by the next test run, and both analyses had
// to be thrown away. A recording that vanishes when the next experiment starts
// cannot support a comparison between two experiments.

#ifndef DEORB_ADAPTER_FLIGHTRECORDER_H
#define DEORB_ADAPTER_FLIGHTRECORDER_H

#include <cstdio>
#include <string>

#include "deorb/adapter/Effectors.h"
#include "deorb/core/Autopilot.h"
#include "deorb/core/Types.h"

class VESSEL;

namespace deorb {
namespace adapter {

class FlightRecorder {
 public:
  ~FlightRecorder();

  // Opens a new file and writes the header. Safe to call again; the previous
  // recording is closed first.
  void start(const std::string &vesselName);

  void stop();

  bool recording() const { return file_ != nullptr; }

  // One row. Does nothing when not recording, so the caller does not have to
  // ask first.
  void sample(const VESSEL *vessel, const Autopilot &autopilot, const VehicleState &state,
              const Command &command, const EffectorState &effectors, double simt,
              double simdt);

  const std::string &path() const { return path_; }

 private:
  std::FILE *file_ = nullptr;
  std::string path_;
  double wallStart_ = 0.0;
  bool stateWentBad_ = false;  // latched when the state stops being finite  // wall clock when the file was opened [s]
  double lastSample_ = -1.0;
};

}  // namespace adapter
}  // namespace deorb

#endif  // DEORB_ADAPTER_FLIGHTRECORDER_H

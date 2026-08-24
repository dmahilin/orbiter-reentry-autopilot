// Drag-profile tracking for a lifting entry.
//
// The v1 implementation of IGuidance, and the only one. Structure from the
// Shuttle entry guidance design: one controller across every entry phase, with
// the reference drag profile supplying what changes between them.
//
// Two loops that must not be confused with one another:
//
//   Bank magnitude controls range. It comes from the drag error and the
//   altitude rate error, converted into a demand for vertical lift.
//
//   Bank sign controls crossrange. It flips when the azimuth error leaves a
//   velocity-dependent deadband, and knows nothing about drag.
//
// Keeping them separate is not a stylistic preference. A single loop trying to
// serve both ends up trading range error against crossrange error, and the
// vehicle chases its own tail.

#ifndef DEORB_CORE_GUIDANCE_DRAGPROFILEGUIDANCE_H
#define DEORB_CORE_GUIDANCE_DRAGPROFILEGUIDANCE_H

#include "deorb/core/guidance/DragProfile.h"
#include "deorb/core/guidance/IGuidance.h"

namespace deorb {
namespace guidance {

class DragProfileGuidance : public IGuidance {
 public:
  const char *name() const override { return "DRAG PROFILE"; }

  bool configure(const VehicleProfile &profile, const PlanetModel &planet,
                 std::string &error) override;

  void reset(const VehicleState &state, const nav::NavSolution &navSolution) override;

  void setTerminalRange(double range) override { terminalRange_ = range; }

  Phase phase() const override { return phase_; }

  Command update(const VehicleState &state, const nav::NavSolution &navSolution,
                 const Target &target, double dt) override;

  bool handover(const VehicleState &state,
                const nav::NavSolution &navSolution) const override;

  const Diagnostics &diagnostics() const override { return diagnostics_; }

  // Exposed for the MFD and the harness: the reference the vehicle is chasing.
  const DragProfile &referenceProfile() const { return reference_; }

 private:
  // Angle of attack schedule: the entry attitude until the vehicle is slow
  // enough to start bleeding it off, then a linear blend to the terminal value.
  double commandedAoa(double mach) const;

  // Bank sign from the azimuth error deadband. Holds the current sign until the
  // error leaves the band, which is what produces a small number of reversals
  // rather than continuous chatter about zero.
  void updateBankSign(const VehicleState &state, const nav::NavSolution &navSolution);

  VehicleProfile vehicle_;
  PlanetModel planet_;
  GuidanceParams params_;
  DragProfile reference_;

  Phase phase_ = Phase::Standby;
  int bankSign_ = 1;
  double commandedBank_ = 0.0;  // magnitude and sign, rate limited [rad]
  bool started_ = false;
  double terminalRange_ = 0.0;

  Diagnostics diagnostics_;
};

}  // namespace guidance
}  // namespace deorb

#endif  // DEORB_CORE_GUIDANCE_DRAGPROFILEGUIDANCE_H

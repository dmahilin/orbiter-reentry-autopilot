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

#include <vector>

#include "deorb/core/guidance/DragProfile.h"
#include "deorb/core/guidance/IGuidance.h"

namespace deorb {
namespace guidance {

class DragProfileGuidance : public IGuidance {
 public:
  const char *name() const override { return "DRAG PROFILE"; }

  double maxEntryMass(double radius) const override { return reference_.maxEntryMass(radius); }
  double referenceAt(double speed, double radius) const override {
    return reference_.drag(speed, radius);
  }

  bool configure(const VehicleProfile &profile, const PlanetModel &planet,
                 std::string &error) override;

  void reset(const VehicleState &state, const nav::NavSolution &navSolution) override;

  void setTerminalRange(double range) override { terminalRange_ = range; }
  void setCaptureZone(bool available, bool inside, double heightExcess) override {
    zoneHeightExcess_ = std::max(heightExcess, 0.0);
    zoneAvailable_ = available;
    inZone_ = inside;
  }

  void setRouteCommand(bool valid, double bank, double aoa, double speedbrake,
                       double remainingEntryRange) override {
    routeValid_ = valid;
    routeBank_ = bank;
    routeAoa_ = aoa;
    routeSpeedbrake_ = speedbrake;
    routeRange_ = remainingEntryRange;
  }

  void setAimLine(double lat, double lon, double bearing, double halfWidth) override {
    aimLineLat_ = lat;
    aimLineLon_ = lon;
    aimLineBearing_ = bearing;
    aimCorridor_ = halfWidth > 0.0 ? halfWidth : 0.0;
  }

  double terminalInterfaceAltitude(const VehicleState &state) const override;

  Footprint footprint(const VehicleState &state) const override;
  double entryInterfaceAltitude(double mass) const override;

  Phase phase() const override { return phase_; }

  Command update(const VehicleState &state, const nav::NavSolution &navSolution,
                 const Target &target, double dt) override;

  bool handover(const VehicleState &state,
                const nav::NavSolution &navSolution) const override;

  const Diagnostics &diagnostics() const override { return diagnostics_; }

  // Exposed for the MFD and the harness: the reference the vehicle is chasing.
  const DragProfile &referenceProfile() const { return reference_; }
  const DragProfile *dragProfile() const override { return &reference_; }

  // The last range solution, including the scale that was asked for before
  // clamping. Profile scale is drag-profile vocabulary and has no place in
  // IGuidance::Diagnostics, so anything wanting to plot it asks the concrete
  // strategy, the way the harness already asks the concrete terminal for its
  // derived geometry.
  const RangeSolution &rangeSolution() const { return rangeSolution_; }

 private:
  // Angle of attack schedule: the entry attitude until the vehicle is slow
  // enough to start bleeding it off, then a linear blend to the terminal value.
  // Attitude the entry flies: the profile's schedule, raised while the range
  // loop has run out of authority.
  //
  // Angle of attack is the entry's largest energy control and it was not being
  // used as one. The drag ceiling is n_max g / sqrt(1 + (L/D)^2), so lift to
  // drag decides how hard the vehicle may brake, and lift to drag is what this
  // moves: for DeltaGlider at Mach 2.5 the ceiling goes from 5.5 m/s2 at the
  // scheduled ten degrees to 12.0 at the entry fifty. The bank magnitude can
  // only throw away lift the vehicle already has; this changes how much drag it
  // is allowed to carry at all.
  double commandedAoa(const VehicleState &state) const;

  // Bank sign from the azimuth error deadband. Holds the current sign until the
  // error leaves the band, which is what produces a small number of reversals
  // rather than continuous chatter about zero.
  //
  // deadbandFloor is the range loop asking for the ground track to be longer:
  // it widens the band so the lateral loop stops nulling an azimuth error that
  // is being held on purpose. The lateral loop still decides the sign and still
  // knows nothing about drag or range.
  void updateBankSign(const VehicleState &state, const nav::NavSolution &navSolution,
                      double deadbandFloor);

  VehicleProfile vehicle_;
  PlanetModel planet_;
  GuidanceParams params_;
  DragProfile reference_;

  Phase phase_ = Phase::Standby;
  int bankSign_ = 1;

  // The line the plan asked the entry to hold, and the corridor either side of
  // it. A zero corridor means no plan, and that is what the deadband fallback
  // keys on.
  // Whether there is a capture zone, and whether the vehicle is in it. Fed in
  // every cycle; the handover reads them and nothing else does.
  bool zoneAvailable_ = false;
  bool inZone_ = false;
  double zoneHeightExcess_ = 0.0;  // [m] above the zone's height window

  double aimLineLat_ = 0.0;
  double aimLineLon_ = 0.0;
  double aimLineBearing_ = 0.0;
  double aimCorridor_ = 0.0;
  double commandedBank_ = 0.0;  // magnitude and sign, rate limited [rad]
  double commandedSpeedbrake_ = 0.0;  // rate limited towards the demand
  bool started_ = false;

  // Attitude ceiling learned from the effectors. Zero means the schedule is
  // being followed as published.

  // Running drag error, so the loop can hold the reference rather than leave a
  // bias for the range loop to absorb by rescaling the profile.
  double dragIntegral_ = 0.0;  // [m/s]
  double terminalRange_ = 0.0;

  // The route's own answers, handed in rather than computed here. See
  // IGuidance::setRouteCommand for what changes hands and why.
  bool routeValid_ = false;
  double routeBank_ = 0.0;
  double routeAoa_ = 0.0;
  double routeSpeedbrake_ = 0.0;
  double routeRange_ = 0.0;
  RangeSolution rangeSolution_;

  Diagnostics diagnostics_;
};

}  // namespace guidance
}  // namespace deorb

#endif  // DEORB_CORE_GUIDANCE_DRAGPROFILEGUIDANCE_H

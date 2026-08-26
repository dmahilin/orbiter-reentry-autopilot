// Measures what the reaction control system actually does.
//
// The attitude loop rests on two things that are not written down anywhere it
// can read them. The first is the sign of SetAttitudeRotLevel: VesselAPI.h
// documents the argument as "RCS thruster level (range -1...+1)" and says
// nothing about which way the vehicle turns for a positive one. The second is
// the torque, which the vehicle profile states from the vessel configuration
// rather than from the vehicle as Orbiter actually flies it.
//
// An attitude loop built on an inverted sign does not hold an attitude. It runs
// away from one, at full deflection, and looks from the outside exactly like a
// gain that is too high. So both are measured here, one axis at a time, by
// commanding a level and reading the angular velocity back.
//
// Runs headless, driven by the DEORB_RCSCHECK environment variable, because
// this is a measurement and not a flight.

#ifndef DEORB_ADAPTER_RCSCHECK_H
#define DEORB_ADAPTER_RCSCHECK_H

#include <cstdio>
#include <string>

class VESSEL;

namespace deorb {

struct VehicleProfile;

namespace adapter {

class RcsCheck {
 public:
  ~RcsCheck();

  // Starts the sequence. Does nothing unless DEORB_RCSCHECK is set, so leaving
  // the call in the step loop costs nothing on a normal flight.
  bool start(const std::string &vesselClass);

  bool running() const { return file_ != nullptr && !done_; }

  // One step of the sequence. Returns true while it owns the vessel, which is
  // the caller's signal not to let the autopilot write to the same effectors.
  bool step(VESSEL *vessel, const VehicleProfile &profile, double simt);

 private:
  // The aerodynamic half, which needs air and therefore its own sequencing.
  bool stepSurfaces(VESSEL *vessel, const VehicleProfile &profile, double simt);
  bool stepTrim(VESSEL *vessel, double simt);

 public:

 private:
  std::FILE *file_ = nullptr;
  double started_ = -1.0;
  bool done_ = false;

  // Segment bookkeeping, so each segment can report the angular acceleration it
  // produced rather than leaving that to be eyeballed off the CSV.
  int segment_ = -1;
  double segmentStart_ = 0.0;
  double rateAtStart_[3] = {0.0, 0.0, 0.0};
  bool nulling_ = true;
  bool finishing_ = false;

  // Second half of the measurement: the aerodynamic surfaces, which need air
  // and therefore cannot be done in the same breath as the jets.
  bool surfaces_ = false;
  int surface_ = 0;
  double surfaceStart_ = 0.0;
  double surfaceRate_[3] = {0.0, 0.0, 0.0};
  bool surfaceSettling_ = true;

  // Third measurement: what angle of attack the vehicle will actually settle at
  // for a given elevator and trim, which is the envelope the schedule has to
  // respect and which nothing in the project has ever measured.
  bool trimSweep_ = false;
  int trimStep_ = 0;
  double trimStart_ = 0.0;
};

}  // namespace adapter
}  // namespace deorb

#endif  // DEORB_ADAPTER_RCSCHECK_H

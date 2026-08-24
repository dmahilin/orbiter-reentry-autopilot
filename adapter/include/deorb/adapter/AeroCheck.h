// Verifies the vehicle profile against what Orbiter actually computes.
//
// The DeltaGlider profile is generated from the vessel source, which is a claim
// that has to be checked against the running simulator rather than believed.
// This logger writes measured and predicted coefficients side by side for every
// flight condition the vessel passes through.
//
// It is off unless <root>\Config\DeorbMFD\aerocheck.enable exists, so nothing
// is written on a normal user install.

#ifndef DEORB_ADAPTER_AEROCHECK_H
#define DEORB_ADAPTER_AEROCHECK_H

#include <cstdio>
#include <string>

#include "deorb/core/VehicleProfile.h"

class VESSEL;

namespace deorb {
namespace adapter {

class AeroCheck {
 public:
  ~AeroCheck();

  // Opens the CSV if the enable file is present. Safe to call repeatedly.
  void start(const std::string &vesselName);

  bool active() const { return file_ != nullptr; }

  // Appends one row, rate limited. Ignores conditions with too little dynamic
  // pressure to divide by.
  void sample(const VESSEL *vessel, const VehicleProfile &profile, double simt);

  void stop();

 private:
  std::FILE *file_ = nullptr;
  double lastSample_ = -1.0;
};

}  // namespace adapter
}  // namespace deorb

#endif  // DEORB_ADAPTER_AEROCHECK_H

#include "deorb/adapter/AeroCheck.h"

#include <windows.h>

#include <cmath>

#include "Orbitersdk.h"
#include "deorb/adapter/Install.h"

namespace deorb {
namespace adapter {

namespace {

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

// Below this the measured coefficients are dominated by division noise.
constexpr double kMinDynPressure = 10.0;  // [Pa]
constexpr double kSampleInterval = 0.25;  // [s]

bool enabled() {
  const std::string dir = configDirectory();
  if (dir.empty()) return false;
  const std::string flag = dir + "\\aerocheck.enable";
  return GetFileAttributesA(flag.c_str()) != INVALID_FILE_ATTRIBUTES;
}

}  // namespace

AeroCheck::~AeroCheck() { stop(); }

void AeroCheck::start(const std::string &vesselName) {
  if (file_ || !enabled()) return;

  const std::string path = orbiterRoot() + "\\deorb_aerocheck_" + vesselName + ".csv";
  file_ = std::fopen(path.c_str(), "w");
  if (!file_) {
    oapiWriteLogV("DeorbMFD: aero check could not open %s", path.c_str());
    return;
  }

  std::fprintf(file_,
               "simt,altitude,mach,aoa_deg,slip_deg,dynp,mass,"
               "lift_N,drag_N,cl_measured,cd_measured,cl_profile,cd_profile\n");
  oapiWriteLogV("DeorbMFD: aero check writing %s", path.c_str());
}

void AeroCheck::sample(const VESSEL *vessel, const VehicleProfile &profile, double simt) {
  if (!file_ || !vessel) return;
  if (lastSample_ >= 0.0 && simt - lastSample_ < kSampleInterval) return;

  VESSEL *v = const_cast<VESSEL *>(vessel);
  const double q = v->GetDynPressure();
  if (q < kMinDynPressure) return;

  const double area = profile.referenceArea;
  if (area <= 0.0) return;

  const double mach = v->GetMachNumber();
  const double aoa = v->GetAOA();

  // GetLift and GetDrag are documented as the sum over all airfoils, and
  // exclude variable drag elements such as gear and airbrake. That is exactly
  // what the profile table covers, so the two are directly comparable.
  const double lift = v->GetLift();
  const double drag = v->GetDrag();

  std::fprintf(file_, "%.3f,%.1f,%.4f,%.3f,%.3f,%.2f,%.1f,%.2f,%.2f,%.6f,%.6f,%.6f,%.6f\n",
               simt, v->GetAltitude(), mach, aoa * kRadToDeg, v->GetSlipAngle() * kRadToDeg, q,
               v->GetMass(), lift, drag, lift / (q * area), drag / (q * area),
               profile.aero.lift(mach, aoa), profile.aero.drag(mach, aoa));

  lastSample_ = simt;
}

void AeroCheck::stop() {
  if (!file_) return;
  std::fclose(file_);
  file_ = nullptr;
  lastSample_ = -1.0;
}

}  // namespace adapter
}  // namespace deorb

#include "deorb/adapter/RcsCheck.h"

#include <cmath>
#include <cstdlib>

#include "Orbitersdk.h"
#include "deorb/core/VehicleProfile.h"

namespace deorb {
namespace adapter {

namespace {

// Each axis is measured from rest, and getting back to rest is part of the
// measurement rather than something to hope for.
//
// The first version of this simply coasted between axes, and the pitch rate it
// had just built up was still there when yaw was commanded. Euler's equations
// then moved it between axes, the pitch rate went to minus one and a third
// radians per second while yaw was being measured, and the yaw number was
// worthless. A rigid body only obeys torque equals inertia times angular
// acceleration one axis at a time when the other two are still.
constexpr double kDwell = 6.0;
constexpr double kAtRest = 1.0e-4;  // [rad/s]
constexpr double kNullTimeout = 40.0;
constexpr int kAxes = 3;

const char *const kAxisName[kAxes] = {"x (pitch)", "y (yaw)", "z (roll)"};

}  // namespace

RcsCheck::~RcsCheck() {
  if (file_) std::fclose(file_);
}

bool RcsCheck::start(const std::string &vesselClass) {
  // Two independent switches. Reading one and falling through the other on the
  // strength of a null pointer is how the surface check silently did nothing:
  // with the jet check explicitly turned off rather than unset, the variable was
  // present, not null, and holding "0", so the test for the second switch was
  // never reached.
  const char *jets = std::getenv("DEORB_RCSCHECK");
  const char *surfaces = std::getenv("DEORB_SURFCHECK");
  const char *trim = std::getenv("DEORB_TRIMSWEEP");
  const bool wantJets = jets && jets[0] != '0';
  const bool wantSurfaces = surfaces && surfaces[0] != '0';
  const bool wantTrim = trim && trim[0] != '0';
  if (!wantJets && !wantSurfaces && !wantTrim) return false;
  surfaces_ = !wantJets && wantSurfaces;
  trimSweep_ = !wantJets && !wantSurfaces && wantTrim;
  if (file_) return true;
  if (done_) return false;

  const std::string path =
      "deorb_rcscheck_" + (vesselClass.empty() ? "vessel" : vesselClass) + ".csv";
  file_ = std::fopen(path.c_str(), "w");
  if (!file_) {
    oapiWriteLogV("DeorbMFD: rcs check cannot open %s", path.c_str());
    return false;
  }
  std::fprintf(file_, "t,axis,phase,level,wx,wy,wz\n");
  oapiWriteLogV("DeorbMFD: rcs check writing %s", path.c_str());
  return true;
}

namespace {

// The surface being measured and which axis it acts on. Elevator on pitch,
// rudder on yaw, aileron on roll, matching what the adapter assumes when it
// splits a demand between a surface and a jet.
struct SurfaceUnderTest {
  AIRCTRL_TYPE control;
  int axis;
  const char *name;
};

const SurfaceUnderTest kSurfaces[3] = {{AIRCTRL_ELEVATOR, 0, "elevator (pitch)"},
                                       {AIRCTRL_RUDDER, 1, "rudder (yaw)"},
                                       {AIRCTRL_AILERON, 2, "aileron (roll)"}};

// The glider's surfaces take about a second to move, so nothing measured before
// they have arrived means anything.
constexpr double kActuatorSettle = 2.0;
constexpr double kSurfaceDwell = 4.0;

}  // namespace

namespace {

// Elevator and trim together, from nothing to everything, so the envelope comes
// out as a curve rather than as a single point.
struct TrimSetting {
  double elevator;
  double trim;
};

const TrimSetting kTrimSweep[6] = {{0.0, 0.0}, {0.5, 0.0}, {1.0, 0.0},
                                   {1.0, 0.5}, {1.0, 1.0}, {0.0, 1.0}};

// Long enough for the vehicle to actually settle, which the first version of
// this was not. Twelve seconds left the pitch rate at two hundredths of a
// radian a second at every point, so what came back was the phase of an
// oscillation rather than the angle the setting holds, and the trim column
// showed no consistent effect at all because of it.
constexpr double kTrimDwell = 45.0;

// What counts as settled. Below this the vehicle is no longer going anywhere
// and the angle it is at is the angle that setting holds.
constexpr double kTrimAtRest = 2.0e-3;  // [rad/s]

}  // namespace

bool RcsCheck::stepTrim(VESSEL *vessel, double simt) {
  const double q = vessel->GetDynPressure();
  if (q < 100.0) {
    if (started_ < 0.0) {
      started_ = simt;
      oapiWriteLog(const_cast<char *>(
          "DeorbMFD: trim sweep waiting for air. It measures the angle of attack the "
          "vehicle actually settles at for each elevator and trim setting, which is the "
          "envelope the angle of attack schedule has to respect and which nothing in "
          "this project has ever measured."));
    }
    return false;
  }

  if (trimStep_ >= 6) return false;

  if (trimStart_ <= 0.0) {
    trimStart_ = simt;
    // The jets are left out of it deliberately. The question is what the
    // aerodynamic surfaces alone can hold, because the jets run out of
    // propellant and the surfaces do not.
    for (int axis = 0; axis < 3; ++axis) vessel->SetAttitudeRotLevel(axis, 0.0);
    vessel->SetControlSurfaceLevel(AIRCTRL_ELEVATOR, kTrimSweep[trimStep_].elevator);
    vessel->SetControlSurfaceLevel(AIRCTRL_ELEVATORTRIM, kTrimSweep[trimStep_].trim);
    vessel->SetControlSurfaceLevel(AIRCTRL_AILERON, 0.0);
    vessel->SetControlSurfaceLevel(AIRCTRL_RUDDER, 0.0);
  }

  if (simt - trimStart_ < kTrimDwell) {
    if (file_) {
      VECTOR3 avel{0.0, 0.0, 0.0};
      vessel->GetAngularVel(avel);
      std::fprintf(file_, "%.3f,%d,trim,%.2f,%.4f,%.4f,%.4f\n", simt - started_, trimStep_,
                   kTrimSweep[trimStep_].elevator, vessel->GetAOA() * 57.29577951308232, q,
                   avel.x);
    }
    return true;
  }

  VECTOR3 avel{0.0, 0.0, 0.0};
  vessel->GetAngularVel(avel);
  const bool settled = std::fabs(avel.x) < kTrimAtRest;
  oapiWriteLogV("DeorbMFD: trim %d: elevator %+.1f trim %+.1f at q %.0f Pa mach %.1f -> aoa "
                "%.2f deg, pitch rate %+.5f rad/s, %s",
                trimStep_, kTrimSweep[trimStep_].elevator, kTrimSweep[trimStep_].trim, q,
                vessel->GetMachNumber(), vessel->GetAOA() * 57.29577951308232, avel.x,
                settled ? "SETTLED" : "still moving, treat as indicative only");

  ++trimStep_;
  trimStart_ = 0.0;
  if (trimStep_ >= 6) {
    oapiWriteLog(const_cast<char *>("DeorbMFD: trim sweep complete"));
    done_ = true;
    if (file_) {
      std::fclose(file_);
      file_ = nullptr;
    }
    return false;
  }
  return true;
}

bool RcsCheck::stepSurfaces(VESSEL *vessel, const VehicleProfile &profile, double simt) {
  const double q = vessel->GetDynPressure();
  VECTOR3 avel{0.0, 0.0, 0.0};
  vessel->GetAngularVel(avel);
  const double rate[3] = {avel.x, avel.y, avel.z};

  // Nothing to measure without air, and nothing worth measuring until there is
  // enough of it that the surface beats the noise.
  if (q < 100.0) {
    if (started_ < 0.0) {
      oapiWriteLogV("DeorbMFD: surface check waiting for air, q %.1f Pa", q);
      started_ = simt;
    }
    return false;
  }

  if (surface_ >= 3) return false;

  const SurfaceUnderTest &under = kSurfaces[surface_];

  if (surfaceSettling_) {
    if (surfaceStart_ <= 0.0) {
      surfaceStart_ = simt;
      for (int i = 0; i < 3; ++i) vessel->SetControlSurfaceLevel(kSurfaces[i].control, 0.0);
    }
    // Null the rates with the jets while the surfaces sit at neutral, so the
    // measurement starts from rest on every axis and Euler coupling has nothing
    // to move between them.
    bool atRest = true;
    for (int axis = 0; axis < 3; ++axis) {
      if (std::fabs(rate[axis]) > 1.0e-4) atRest = false;
      vessel->SetAttitudeRotLevel(axis, std::max(-1.0, std::min(1.0, -rate[axis] * 200.0)));
    }
    if (atRest || simt - surfaceStart_ > 30.0) {
      surfaceSettling_ = false;
      surfaceStart_ = simt;
      for (int i = 0; i < 3; ++i) surfaceRate_[i] = rate[i];
      for (int axis = 0; axis < 3; ++axis) vessel->SetAttitudeRotLevel(axis, 0.0);
      vessel->SetControlSurfaceLevel(under.control, 1.0);
      oapiWriteLogV("DeorbMFD: surface %s: full positive deflection at q %.0f Pa", under.name, q);
    }
    return true;
  }

  const double elapsed = simt - surfaceStart_;
  if (elapsed < kActuatorSettle) {
    // Actuator still travelling. Re-baseline every step until it has arrived,
    // so the dwell below measures the surface and not the actuator.
    for (int i = 0; i < 3; ++i) surfaceRate_[i] = rate[i];
    return true;
  }
  if (elapsed < kActuatorSettle + kSurfaceDwell) return true;

  const double gained = rate[under.axis] - surfaceRate_[under.axis];
  const double measured = gained / kSurfaceDwell;
  const double mass = vessel->GetMass();
  VECTOR3 pmi{0.0, 0.0, 0.0};
  vessel->GetPMI(pmi);
  const double inertia[3] = {mass * pmi.x, mass * pmi.y, mass * pmi.z};
  const double perPa[3] = {profile.elevatorPitchTorquePerPa, profile.rudderYawTorquePerPa,
                           profile.aileronRollTorquePerPa};

  oapiWriteLogV("DeorbMFD: surface %s: MEASURED %+.6f rad/s2 at q %.0f Pa, implies %+.2f N m per Pa "
                "against %.2f in the profile",
                under.name, measured, q, measured * inertia[under.axis] / q, perPa[under.axis]);
  oapiWriteLogV("DeorbMFD: surface %s: SIGN %s the jets on the same axis",
                under.name, measured > 0.0 ? "AGREES with" : "IS OPPOSITE to");

  vessel->SetControlSurfaceLevel(under.control, 0.0);
  ++surface_;
  surfaceSettling_ = true;
  surfaceStart_ = 0.0;
  if (surface_ >= 3) {
    oapiWriteLog(const_cast<char *>("DeorbMFD: surface check complete"));
    done_ = true;
    if (file_) {
      std::fclose(file_);
      file_ = nullptr;
    }
    return false;
  }
  return true;
}

bool RcsCheck::step(VESSEL *vessel, const VehicleProfile &profile, double simt) {
  if (!file_ || done_ || !vessel) return false;
  if (trimSweep_) return stepTrim(vessel, simt);
  if (surfaces_) return stepSurfaces(vessel, profile, simt);

  if (started_ < 0.0) {
    started_ = simt;
    segment_ = 0;
    segmentStart_ = simt;
    nulling_ = true;
    oapiWriteLog(const_cast<char *>(
        "DeorbMFD: rcs check: each axis is brought to rest, then commanded to +1 "
        "for a fixed dwell, and the angular velocity is read back. The sign of "
        "SetAttitudeRotLevel is undocumented and the torque figures in the "
        "profile were copied from the vessel configuration, not measured."));
  }

  VECTOR3 avel{0.0, 0.0, 0.0};
  vessel->GetAngularVel(avel);
  const double rate[kAxes] = {avel.x, avel.y, avel.z};

  const double mass = vessel->GetMass();
  VECTOR3 pmi{0.0, 0.0, 0.0};
  vessel->GetPMI(pmi);
  const double inertia[kAxes] = {mass * pmi.x, mass * pmi.y, mass * pmi.z};
  const double torque[kAxes] = {profile.rcsPitchTorque, profile.rcsYawTorque,
                                profile.rcsRollTorque};

  double level[kAxes] = {0.0, 0.0, 0.0};
  const double elapsed = simt - segmentStart_;

  if (nulling_) {
    bool atRest = true;
    for (int axis = 0; axis < kAxes; ++axis) {
      if (std::fabs(rate[axis]) > kAtRest) atRest = false;
      // Deadbeat against the rate, saturated. Nulling is not the measurement,
      // so it only has to be quick and stable, not elegant.
      level[axis] = std::max(-1.0, std::min(1.0, -rate[axis] * 200.0));
    }

    if (finishing_) {
      if (atRest || elapsed > kNullTimeout) {
        for (int axis = 0; axis < kAxes; ++axis) vessel->SetAttitudeRotLevel(axis, 0.0);
        done_ = true;
        std::fclose(file_);
        file_ = nullptr;
        oapiWriteLogV("DeorbMFD: rcs check complete, vehicle back at rest "
                      "(%+.6f %+.6f %+.6f rad/s)", rate[0], rate[1], rate[2]);
        return false;
      }
      for (int axis = 0; axis < kAxes; ++axis) vessel->SetAttitudeRotLevel(axis, level[axis]);
      std::fprintf(file_, "%.3f,%d,stop,%.3f,%.6f,%.6f,%.6f\n", simt - started_, kAxes, 0.0,
                   rate[0], rate[1], rate[2]);
      return true;
    }

    if (atRest || elapsed > kNullTimeout) {
      if (!atRest) {
        oapiWriteLogV("DeorbMFD: rcs axis %d %s: could not be brought to rest in %.0f s, "
                      "residual %+.6f %+.6f %+.6f rad/s",
                      segment_, kAxisName[segment_], kNullTimeout, rate[0], rate[1], rate[2]);
      }
      if (inertia[segment_] > 0.0) {
        oapiWriteLogV("DeorbMFD: rcs axis %d %s: profile predicts %.5f rad/s2 "
                      "(torque %.0f N m, inertia %.0f kg m2)",
                      segment_, kAxisName[segment_], torque[segment_] / inertia[segment_],
                      torque[segment_], inertia[segment_]);
      }
      nulling_ = false;
      segmentStart_ = simt;
      rateAtStart_[0] = rate[0];
      rateAtStart_[1] = rate[1];
      rateAtStart_[2] = rate[2];
    }
  } else if (elapsed < kDwell) {
    level[segment_] = 1.0;
  } else {
    const double gained[kAxes] = {rate[0] - rateAtStart_[0], rate[1] - rateAtStart_[1],
                                  rate[2] - rateAtStart_[2]};
    const double measured = gained[segment_] / kDwell;

    // The torque this actually implies, which is the number the profile should
    // have carried in the first place. Reported next to what the profile says so
    // the two can be compared without arithmetic.
    oapiWriteLogV("DeorbMFD: rcs axis %d %s: MEASURED %+.5f rad/s2, cross-axis %+.5f %+.5f "
                  "%+.5f rad/s",
                  segment_, kAxisName[segment_], measured, gained[0], gained[1], gained[2]);
    if (inertia[segment_] > 0.0) {
      const double implied = measured * inertia[segment_];
      oapiWriteLogV("DeorbMFD: rcs axis %d %s: implies torque %.0f N m against %.0f in the "
                    "profile, a factor of %.2f",
                    segment_, kAxisName[segment_], implied, torque[segment_],
                    torque[segment_] > 0.0 ? implied / torque[segment_] : 0.0);
    }

    ++segment_;
    nulling_ = true;
    segmentStart_ = simt;
    if (segment_ >= kAxes) {
      // Stop the vehicle before letting go of it. The last segment leaves it
      // turning at about a radian a second on whichever axis was measured last,
      // and a measurement that hands back a spinning vehicle has broken the
      // thing it was measuring.
      finishing_ = true;
    }
  }

  for (int axis = 0; axis < kAxes; ++axis) vessel->SetAttitudeRotLevel(axis, level[axis]);

  const int reported = segment_ < kAxes ? segment_ : kAxes - 1;
  std::fprintf(file_, "%.3f,%d,%s,%.3f,%.6f,%.6f,%.6f\n", simt - started_, segment_,
               nulling_ ? "null" : "fire", level[reported], rate[0], rate[1], rate[2]);
  return true;
}

}  // namespace adapter
}  // namespace deorb

// Flies the whole descent against the standalone 3-DOF model: entry
// guidance from the entry interface, then the terminal phase to touchdown.
//
// This is step 2 of the testing workflow: change core, run its unit tests, then
// run the trajectory here and look at the drag-velocity plot before anything
// touches Orbiter. Needs no simulator and no graphics.
//
//   deorb_entrysim <profile.cfg> [options]
//     --range   <km>    ground range from entry interface to the target
//     --speed   <m/s>   entry interface speed
//     --alt     <m>     entry interface altitude
//     --fpa     <deg>   entry flight path angle, negative descending
//     --cross   <km>    initial crossrange, positive means target lies right
//     --mass    <kg>
//     --dt      <s>     integration step
//     --csv     <path>  telemetry output
//
// Exit code is 0 when the entry reaches the terminal interface, 1 when it does
// not, so the batch harness can treat this as a pass or fail.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

#include "deorb/core/Autopilot.h"
#include "deorb/core/guidance/DragProfileGuidance.h"
#include "deorb/core/nav/Nav.h"
#include "deorb/core/terminal/TaemTerminal.h"

#include <memory>
#include "deorb/sim3dof/Sim3dof.h"

namespace {

constexpr double kDeg = 3.14159265358979323846 / 180.0;

deorb::PlanetModel earth() {
  deorb::PlanetModel p;
  p.meanRadius = 6371000.0;
  p.mu = 3.986004418e14;
  p.rotationRate = 7.292115e-5;
  p.surfaceDensity = 1.225;
  p.scaleHeight = 8500.0;
  p.speedOfSoundSL = 340.0;
  return p;
}

struct Options {
  std::string profilePath;
  std::string csvPath;
  double rangeKm = 3700.0;
  double speed = 7800.0;
  double altitude = 120000.0;
  double fpaDeg = -1.2;
  double crossKm = 0.0;
  double mass = 15470.0;
  double dt = 0.5;

  // Overrides for tuning. NaN means "leave the profile value alone". Sweeping
  // these from a script beats rewriting the profile between runs, and it keeps
  // the shipped profile honest while candidates are being tried.
  double aoaDeg = std::numeric_limits<double>::quiet_NaN();
  double maxBankDeg = std::numeric_limits<double>::quiet_NaN();
  double dragGain = std::numeric_limits<double>::quiet_NaN();
  double altRateGain = std::numeric_limits<double>::quiet_NaN();
  double aggressiveness = std::numeric_limits<double>::quiet_NaN();
  double scaleRate = std::numeric_limits<double>::quiet_NaN();
  double deadbandLowDeg = std::numeric_limits<double>::quiet_NaN();
  double deadbandHighDeg = std::numeric_limits<double>::quiet_NaN();
  bool quiet = false;
};

bool parseOptions(int argc, char **argv, Options &out) {
  if (argc < 2) return false;
  out.profilePath = argv[1];
  for (int i = 2; i + 1 < argc; i += 2) {
    const std::string key = argv[i];
    const double value = std::atof(argv[i + 1]);
    if (key == "--range") out.rangeKm = value;
    else if (key == "--speed") out.speed = value;
    else if (key == "--alt") out.altitude = value;
    else if (key == "--fpa") out.fpaDeg = value;
    else if (key == "--cross") out.crossKm = value;
    else if (key == "--mass") out.mass = value;
    else if (key == "--dt") out.dt = value;
    else if (key == "--csv") out.csvPath = argv[i + 1];
    else if (key == "--aoa") out.aoaDeg = value;
    else if (key == "--maxbank") out.maxBankDeg = value;
    else if (key == "--draggain") out.dragGain = value;
    else if (key == "--altrategain") out.altRateGain = value;
    else if (key == "--aggr") out.aggressiveness = value;
    else if (key == "--scalerate") out.scaleRate = value;
    else if (key == "--deadbandlow") out.deadbandLowDeg = value;
    else if (key == "--deadbandhigh") out.deadbandHighDeg = value;
    else if (key == "--quiet") out.quiet = value != 0.0;
    else {
      std::fprintf(stderr, "unknown option %s\n", key.c_str());
      return false;
    }
  }
  return true;
}

// Everything worth scoring about one run.
struct Score {
  bool reachedTerminal = false;
  double flightTime = 0.0;
  double finalSpeed = 0.0;
  double finalAltitude = 0.0;
  // Measured once, at the terminal interface, and never again: it scores how
  // well the ENTRY delivered. Positive means the entry arrived with more range
  // left than the terminal phase needs, negative means it arrived too close.
  // It is not the miss distance; the touchdown figures below are.
  double rangeErrorAtTerminal = 0.0;
  double crossrangeAtTerminal = 0.0;
  double peakDrag = 0.0;
  double peakDynPressure = 0.0;
  double peakLoadFactor = 0.0;
  double peakTrackingError = 0.0;  // largest drag error while closed loop
  double rmsTrackingError = 0.0;
  int bankReversals = 0;
  double bankTravel = 0.0;  // total bank motion, a proxy for control activity

  // Touchdown, which is the only result that finally matters.
  bool touchedDown = false;
  double touchdownSpeed = 0.0;
  double touchdownSinkRate = 0.0;
  double touchdownAlongTrack = 0.0;  // past the threshold, negative is short
  double touchdownCrossTrack = 0.0;  // positive is right of the centreline
  double touchdownHeadingError = 0.0;

  // Whether the entry had range authority throughout, and how badly it did not.
  // A run that saturates has stopped being guided, and a touchdown after that
  // is luck rather than performance. An optimiser given only touchdown accuracy
  // will happily buy it with saturation, so saturation has to appear in the
  // score in its own right. Weighting it is a human decision, not made here.
  double worstRangeMargin = 0.0;   // most negative reached, so most long [m]
  double timeEnergyHigh = 0.0;     // seconds with no range authority [s]
  double timeEnergyLow = 0.0;      // [s]
  double peakRequiredScale = 0.0;  // largest scale the range loop asked for
  double peakSTurnAzimuth = 0.0;   // largest recovery offset commanded [rad]
  double peakCrossrange = 0.0;     // largest lateral offset built [m]

  // A run the airspeed floor had to save is not a good run even if it lands,
  // and one that reached the recovery latch is a failure whatever the miss
  // distance says. Both are recorded so the cost function can price them;
  // deciding what they are worth against touchdown accuracy is the human part.
  double speedLimitedTime = 0.0;
  double speedRecoveryTime = 0.0;
  double minSpeedMargin = 1e30;  // smallest q over q_floor in the terminal phase
};

}  // namespace

int main(int argc, char **argv) {
  Options opt;
  if (!parseOptions(argc, argv, opt)) {
    std::fprintf(stderr,
                 "usage: %s <profile.cfg> [--range km] [--speed m/s] [--alt m] "
                 "[--fpa deg] [--cross km] [--mass kg] [--dt s] [--csv path]\n",
                 argv[0]);
    return 2;
  }

  std::ifstream in(opt.profilePath);
  if (!in) {
    std::fprintf(stderr, "cannot open %s\n", opt.profilePath.c_str());
    return 2;
  }
  deorb::VehicleProfile vehicle;
  std::string error;
  if (!deorb::loadVehicleProfile(in, vehicle, error)) {
    std::fprintf(stderr, "%s\n", error.c_str());
    return 2;
  }

  // Apply tuning overrides before anything reads the profile.
  if (std::isfinite(opt.aoaDeg)) vehicle.entryAoa = opt.aoaDeg * kDeg;
  if (std::isfinite(opt.maxBankDeg)) vehicle.maxBankAngle = opt.maxBankDeg * kDeg;
  if (std::isfinite(opt.dragGain)) vehicle.guidance.dragGain = opt.dragGain;
  if (std::isfinite(opt.altRateGain)) vehicle.guidance.altRateGain = opt.altRateGain;
  if (std::isfinite(opt.aggressiveness))
    vehicle.guidance.profileAggressiveness = opt.aggressiveness;
  if (std::isfinite(opt.scaleRate)) vehicle.guidance.profileScaleRate = opt.scaleRate;
  if (std::isfinite(opt.deadbandLowDeg))
    vehicle.guidance.azimuthDeadbandLow = opt.deadbandLowDeg * kDeg;
  if (std::isfinite(opt.deadbandHighDeg))
    vehicle.guidance.azimuthDeadbandHigh = opt.deadbandHighDeg * kDeg;

  const deorb::PlanetModel planet = earth();

  // The Shuttle Landing Facility, which is where this is eventually going.
  deorb::Target target;
  target.valid = true;
  target.lat = 28.6156 * kDeg;
  target.lon = -80.6944 * kDeg;
  target.elevation = 3.0;
  target.heading = 330.0 * kDeg;

  // Place the entry interface up-range of the runway, offset laterally by the
  // requested crossrange. Approaching from the west, as an entry from a
  // prograde orbit does.
  const double approachBearing = 110.0 * kDeg;  // from the interface towards the site
  double entryLat = 0.0, entryLon = 0.0;
  deorb::nav::destination(target.lat, target.lon, approachBearing + 180.0 * kDeg,
                          opt.rangeKm * 1000.0, planet.meanRadius, entryLat, entryLon);
  if (opt.crossKm != 0.0) {
    double offLat = 0.0, offLon = 0.0;
    deorb::nav::destination(entryLat, entryLon, approachBearing - 90.0 * kDeg,
                            opt.crossKm * 1000.0, planet.meanRadius, offLat, offLon);
    entryLat = offLat;
    entryLon = offLon;
  }

  deorb::sim3dof::InitialConditions ic;
  ic.latitude = entryLat;
  ic.longitude = entryLon;
  ic.altitude = opt.altitude;
  ic.speed = opt.speed;
  ic.fpa = opt.fpaDeg * kDeg;
  ic.heading = deorb::nav::greatCircleBearing(entryLat, entryLon, target.lat, target.lon);
  ic.mass = opt.mass;

  deorb::sim3dof::Model model(planet, vehicle);
  model.reset(ic);

  deorb::nav::NavSolution solution = deorb::nav::solve(model.state(), target, planet);

  deorb::Autopilot autopilot;
  autopilot.setPlanet(planet);
  autopilot.setTarget(target);
  autopilot.setProfile(vehicle);
  auto guidance = std::make_unique<deorb::guidance::DragProfileGuidance>();
  deorb::guidance::DragProfileGuidance *guidanceView = guidance.get();
  autopilot.setGuidance(std::move(guidance));
  auto terminal = std::make_unique<deorb::terminal::TaemTerminal>();
  deorb::terminal::TaemTerminal *terminalView = terminal.get();
  autopilot.setTerminal(std::move(terminal));

  if (!autopilot.engage(model.state())) {
    std::fprintf(stderr, "autopilot refused to engage: %s\n", autopilot.status().c_str());
    return 2;
  }

  if (!opt.quiet) {
    const deorb::terminal::DerivedGeometry &geom = terminalView->geometry();
    std::printf("terminal geometry derived from the vehicle\n");
    std::printf("  outer glide slope : %6.2f deg\n", geom.outerGlideSlope / kDeg);
    std::printf("  inner glide slope : %6.2f deg\n", geom.innerGlideSlope / kDeg);
    std::printf("  alignment radius  : %6.0f m\n", geom.hacRadius);
    std::printf("  flare entry       : %6.0f m\n", geom.flareEntry);
    std::printf("  range consumed    : %6.1f km   (profile says %.1f km)\n\n",
                geom.consumedRange / 1000.0);
  }

  std::FILE *csv = nullptr;
  if (!opt.csvPath.empty()) {
    csv = std::fopen(opt.csvPath.c_str(), "w");
    if (csv) {
      std::fprintf(csv,
                   "t,lat_deg,lon_deg,altitude,speed,mach,fpa_deg,drag,bank_deg,"
                   "aoa_deg,speedbrake,range_km,cross_km,az_err_deg,dynp,load_g,"
                   "d_ref,rng_err,hac_r,hac_trim,e_err,q_min,limiter,phase,leg,"
                   "e_state,rng_margin,scale,req_scale,sturn_deg,aoa_bias,d_ref_alt\n");
    }
  }

  Score score;
  double previousBank = 0.0;
  double previousAltitude = model.state().altitude;
  int previousSign = 0;
  double errorSquaredSum = 0.0;
  int closedLoopSamples = 0;

  const double gSurface = planet.mu / (planet.meanRadius * planet.meanRadius);
  const int maxSteps = static_cast<int>(6000.0 / opt.dt);

  for (int step = 0; step < maxSteps; ++step) {
    const deorb::VehicleState &state = model.state();
    solution = deorb::nav::solve(state, target, planet);

    const double heightAboveRunway = state.altitude - target.elevation;
    if (heightAboveRunway <= 0.0) {
      score.touchedDown = true;
      score.touchdownSpeed = state.groundSpeed;
      score.touchdownSinkRate = -state.groundSpeed * std::sin(state.fpa);
      const double bearing =
          deorb::nav::greatCircleBearing(state.lat, state.lon, target.lat, target.lon);
      const double fromThreshold =
          deorb::nav::wrapPi(bearing + 3.14159265358979323846 - target.heading);
      score.touchdownAlongTrack = solution.rangeToGo * std::cos(fromThreshold);
      score.touchdownCrossTrack = solution.rangeToGo * std::sin(fromThreshold);
      score.touchdownHeadingError = deorb::nav::wrapPi(state.heading - target.heading);
      break;
    }
    if (state.groundSpeed <= vehicle.guidance.taemVelocity && !score.reachedTerminal) {
      score.reachedTerminal = true;
      score.rangeErrorAtTerminal = solution.rangeToGo - terminalView->consumedRange();
      score.crossrangeAtTerminal = solution.crossrange;
    }

    const deorb::Command command = autopilot.update(state, opt.dt);
    if (!command.valid) break;

    const double loadFactor = std::sqrt(state.dragAccel * state.dragAccel +
                                        state.liftAccel * state.liftAccel) / gSurface;
    score.peakDrag = std::max(score.peakDrag, state.dragAccel);
    score.peakDynPressure = std::max(score.peakDynPressure, state.dynPressure);
    score.peakLoadFactor = std::max(score.peakLoadFactor, loadFactor);

    if (deorb::isEntryPhase(autopilot.phase())) {
      const deorb::guidance::Diagnostics &gd = guidanceView->diagnostics();
      score.worstRangeMargin = std::min(score.worstRangeMargin, gd.rangeMargin);
      score.peakSTurnAzimuth = std::max(score.peakSTurnAzimuth, gd.sTurnAzimuth);
      score.peakRequiredScale =
          std::max(score.peakRequiredScale, guidanceView->rangeSolution().requiredScale);
      score.peakCrossrange = std::max(score.peakCrossrange, std::fabs(solution.crossrange));
      if (gd.energyState == deorb::guidance::EnergyState::High)
        score.timeEnergyHigh += opt.dt;
      if (gd.energyState == deorb::guidance::EnergyState::Low)
        score.timeEnergyLow += opt.dt;
    }

    if (!deorb::isEntryPhase(autopilot.phase())) {
      const deorb::terminal::TerminalState &ts = terminalView->terminalState();
      if (ts.speedLimited) score.speedLimitedTime += opt.dt;
      if (ts.speedRecovery) score.speedRecoveryTime += opt.dt;
      if (ts.minDynPressure > 0.0) {
        score.minSpeedMargin =
            std::min(score.minSpeedMargin, state.dynPressure / ts.minDynPressure);
      }
    }

    const deorb::guidance::IGuidance *g = autopilot.guidanceStrategy();
    if (g && deorb::isEntryPhase(autopilot.phase()) && g->diagnostics().reference > 0.0) {
      const double error = g->diagnostics().error;
      score.peakTrackingError = std::max(score.peakTrackingError, std::fabs(error));
      errorSquaredSum += error * error;
      ++closedLoopSamples;
      if (previousSign != 0 && g->diagnostics().bankSign != previousSign) ++score.bankReversals;
      previousSign = g->diagnostics().bankSign;
    }
    score.bankTravel += std::fabs(command.bank - previousBank);
    previousBank = command.bank;

    if (csv) {
      const deorb::terminal::TerminalState &ts = terminalView->terminalState();
      const deorb::guidance::Diagnostics &gd = guidanceView->diagnostics();
      const double dRef = gd.reference;
      const double rngErr = gd.rangeError;
      std::fprintf(csv,
                   "%.2f,%.6f,%.6f,%.1f,%.2f,%.3f,%.3f,%.4f,%.2f,%.2f,%.3f,%.2f,%.2f,"
                   "%.2f,%.1f,%.3f,%.4f,%.0f,%.0f,%.0f,%.0f,%.0f,%s,%s,%s,"
                                      // Two more conversions, because two more arguments were
                   // already being passed and thrown away. The angle-of-attack
                   // bias and the reference altitude were computed for every
                   // sample of every harness run and handed to fprintf with
                   // nowhere to land: 32 arguments against 30 conversions. The
                   // cost of computing them was already paid; only the record
                   // was missing.
                   "%s,%.0f,%.3f,%.3f,%.2f,%.3f,%.1f\n",
                   state.time, state.lat / kDeg, state.lon / kDeg,
                   heightAboveRunway, state.groundSpeed, state.mach, state.fpa / kDeg,
                   state.dragAccel, command.bank / kDeg, command.aoa / kDeg,
                   command.speedbrake, solution.rangeToGo / 1000.0,
                   solution.crossrange / 1000.0, solution.azimuthError / kDeg,
                   state.dynPressure, loadFactor, dRef, rngErr,
                   ts.turnRadius, ts.turnRadiusTrim,
                   ts.energyError, ts.minDynPressure, ts.limiter,
                   deorb::phaseName(autopilot.phase()),
                   deorb::terminal::TaemTerminal::legName(terminalView->leg()),
                   deorb::guidance::energyStateName(gd.energyState), gd.rangeMargin,
                   guidanceView->rangeSolution().scale,
                   guidanceView->rangeSolution().requiredScale, gd.sTurnAzimuth / kDeg,
                   gd.aoaBias / kDeg,
                   guidanceView->referenceProfile().referenceAltitude(state.groundSpeed,
                                                                     state.radius));
    }

    previousAltitude = state.altitude;
    model.step(command, opt.dt);
  }
  (void)previousAltitude;

  if (csv) std::fclose(csv);

  const deorb::VehicleState &final = model.state();
  score.flightTime = final.time;
  score.finalSpeed = final.groundSpeed;
  score.finalAltitude = final.altitude;
  if (!score.reachedTerminal) {
    // Never got there. Record the end of run instead, so a run that skipped out
    // still scores something, and let the reachedTerminal flag say which it is.
    score.rangeErrorAtTerminal = solution.rangeToGo - terminalView->consumedRange();
    score.crossrangeAtTerminal = solution.crossrange;
  }
  score.rmsTrackingError =
      closedLoopSamples > 0 ? std::sqrt(errorSquaredSum / closedLoopSamples) : 0.0;

  if (opt.quiet) {
    // One comma-separated line per run, so a sweep can be scored by a script
    // without parsing prose.
    std::printf("%d,%.1f,%.1f,%.1f,%.2f,%.2f,%.0f,%.3f,%d,%.0f\n",
                score.reachedTerminal ? 1 : 0, score.flightTime,
                score.rangeErrorAtTerminal / 1000.0, score.crossrangeAtTerminal / 1000.0,
                score.peakDrag, score.peakLoadFactor, score.peakDynPressure,
                score.rmsTrackingError, score.bankReversals, score.bankTravel / kDeg);
    return score.touchedDown ? 0 : 1;
  }

  std::printf("entry from %.0f m/s at %.0f km, %.0f km to run, %.0f km crossrange\n",
              opt.speed, opt.altitude / 1000.0, opt.rangeKm, opt.crossKm);
  std::printf("  reached terminal interface : %s\n", score.reachedTerminal ? "yes" : "NO");
  std::printf("  flight time                : %8.1f s\n", score.flightTime);
  std::printf("  final speed                : %8.1f m/s\n", score.finalSpeed);
  std::printf("  final altitude             : %8.1f km\n", score.finalAltitude / 1000.0);
  std::printf("  entry delivery error       : %8.1f km   <- + long, - short, at handover\n",
              score.rangeErrorAtTerminal / 1000.0);
  std::printf("  crossrange left            : %8.1f km\n",
              score.crossrangeAtTerminal / 1000.0);
  std::printf("  peak drag                  : %8.2f m/s2\n", score.peakDrag);
  std::printf("  peak dynamic pressure      : %8.0f Pa    (limit %.0f)\n",
              score.peakDynPressure, vehicle.maxDynPressure);
  std::printf("  peak load factor           : %8.2f g\n", score.peakLoadFactor);
  std::printf("  airspeed margin, worst     : %8.2f      (1.0 is the floor)\n",
              score.minSpeedMargin < 1e29 ? std::sqrt(score.minSpeedMargin) : 0.0);
  std::printf("  time on the airspeed floor : %8.1f s\n", score.speedLimitedTime);
  std::printf("  time in speed recovery     : %8.1f s   <- a failure, not a cost\n",
              score.speedRecoveryTime);
  std::printf("  drag tracking error, peak  : %8.3f m/s2\n", score.peakTrackingError);
  std::printf("  drag tracking error, rms   : %8.3f m/s2\n", score.rmsTrackingError);
  std::printf("  entry with no range authy  : %8.1f s high, %.1f s low\n",
              score.timeEnergyHigh, score.timeEnergyLow);
  std::printf("  worst range margin         : %8.1f km  (negative is long)\n",
              score.worstRangeMargin / 1000.0);
  std::printf("  largest S-turn offset      : %8.1f deg\n", score.peakSTurnAzimuth / kDeg);
  std::printf("  largest crossrange built   : %8.1f km\n", score.peakCrossrange / 1000.0);
  std::printf("  bank reversals             : %8d\n", score.bankReversals);
  std::printf("  total bank travel          : %8.0f deg   <- control activity\n",
              score.bankTravel / kDeg);
  std::printf("\n  touchdown                  : %s\n",
              score.touchedDown ? "yes" : "NO");
  if (score.touchedDown) {
    std::printf("    along the runway         : %8.0f m from the threshold\n",
                score.touchdownAlongTrack);
    std::printf("    off the centreline       : %8.0f m\n", score.touchdownCrossTrack);
    std::printf("    speed                    : %8.1f m/s  (target %.0f)\n",
                score.touchdownSpeed, vehicle.touchdownSpeed);
    std::printf("    sink rate                : %8.1f m/s\n", score.touchdownSinkRate);
    std::printf("    heading error            : %8.1f deg\n",
                score.touchdownHeadingError / kDeg);
  }

  return score.touchedDown ? 0 : 1;
}

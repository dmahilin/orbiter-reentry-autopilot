#include "deorb/adapter/FlightRecorder.h"

#include <windows.h>

#include <cmath>
#include <string>
#include <cstdio>
#include <fstream>

#include "Orbitersdk.h"
#include "deorb/adapter/Install.h"
#include "deorb/core/guidance/DragProfileGuidance.h"
#include "deorb/core/terminal/TaemTerminal.h"

namespace deorb {
namespace adapter {

namespace {

// Angle between where the nose points and where the vehicle is going, asked of
// Orbiter directly.
//
// Every other attitude number in this file passes through the adapter's own
// frames, so all of them agree with each other whether or not any of them is
// right. This one does not: the nose comes from GlobalRot of the body z axis
// and the velocity from GetRelativeVel, both in Orbiter's ecliptic frame, and
// nothing of ours touches either. Zero means flying nose first, a hundred and
// eighty means flying tail first, which is the attitude a main engine deorbit
// burn is flown in.
double noseAgainstVelocity(VESSEL *v) {
  if (!v) return 0.0;
  OBJHANDLE hRef = v->GetSurfaceRef();
  if (!hRef) hRef = v->GetGravityRef();
  if (!hRef) return 0.0;

  VECTOR3 velocity{0.0, 0.0, 0.0};
  v->GetRelativeVel(hRef, velocity);
  const double speed = std::sqrt(dotp(velocity, velocity));
  if (speed <= 0.0) return 0.0;

  VECTOR3 nose{0.0, 0.0, 0.0};
  v->GlobalRot(_V(0.0, 0.0, 1.0), nose);
  const double cosine = dotp(nose, velocity) / speed;
  return std::acos(cosine < -1.0 ? -1.0 : (cosine > 1.0 ? 1.0 : cosine));
}

}  // namespace


namespace {

constexpr double kRadToDeg = 57.29577951308232;

// Ten hertz. The guidance runs every step and the step is whatever Orbiter
// gives it, which under time acceleration can be large; sampling on simulated
// time instead keeps the file readable and comparable with the harness, which
// steps at half a second.
constexpr double kSampleInterval = 0.1;  // [s]

}  // namespace

FlightRecorder::~FlightRecorder() { stop(); }

namespace {

// How many previous flights survive. Ten is arbitrary the way a wardrobe size
// is arbitrary: large enough that a day of testing fits, small enough that the
// Orbiter directory does not fill up unnoticed.
constexpr int kFlightsKept = 9;

std::string indexedPath(const std::string &stem, int index) {
  return stem + "." + std::to_string(index) + ".csv";
}

}  // namespace

void FlightRecorder::start(const std::string &vesselName) {
  stop();
  const std::string stem = orbiterRoot() + "\\deorb_flight_" + vesselName;
  path_ = stem + ".csv";

  // Rotate the previous flights instead of destroying them.
  //
  // This opened the same filename with "w" on every engagement, so starting a
  // flight deleted the one before it. That is not a tidiness question. Twice on
  // 2026-08-27 a recording was overwritten WHILE it was being analysed - once by
  // a code audit reading a file that a new session had just truncated underneath
  // it, once by the next test run - and both times the analysis and the
  // conclusions drawn from it had to be thrown away. A recording that vanishes
  // when the next experiment starts cannot support a comparison between two
  // experiments, which is the only kind of statement this project makes.
  //
  // The current flight keeps the plain name, so every tool and every habit that
  // points at it still works. The previous ones shift down by one.
  std::remove(indexedPath(stem, kFlightsKept).c_str());
  for (int i = kFlightsKept - 1; i >= 1; --i) {
    std::rename(indexedPath(stem, i).c_str(), indexedPath(stem, i + 1).c_str());
  }

  // The one rename that matters, and it is checked.
  //
  // The others shifting old files along can fail harmlessly. This one moves the
  // recording that is about to be overwritten, and if it fails the fopen below
  // truncates the very file the rotation exists to save - which is the original
  // fault wearing the fix as a disguise. It fails for an ordinary reason: on
  // Windows a file open in another program cannot be renamed, and the program
  // holding it open is usually the analysis that is reading the last flight.
  //
  // So a failed rotation moves the NEW recording aside instead of the old one.
  // Nothing is lost, the log says where the file went, and the flight is still
  // recorded.
  bool rotated = true;
  if (std::ifstream previous{path_}; previous.good()) {
    previous.close();
    rotated = std::rename(path_.c_str(), indexedPath(stem, 1).c_str()) == 0;
  }
  if (!rotated) {
    for (int i = 2; i <= 99; ++i) {
      const std::string alternative = stem + ".new" + std::to_string(i) + ".csv";
      std::ifstream taken{alternative};
      if (!taken.good()) {
        oapiWriteLogV("DeorbMFD: %s could not be rotated, probably open elsewhere. "
                      "This flight goes to %s instead, and the previous one is kept.",
                      path_.c_str(), alternative.c_str());
        path_ = alternative;
        break;
      }
    }
  }

  file_ = std::fopen(path_.c_str(), "w");
  if (!file_) {
    oapiWriteLogV("DeorbMFD: flight recorder could not open %s", path_.c_str());
    return;
  }
  lastSample_ = -1.0;

  // Close to the harness column order, then what only Orbiter can supply.
  //
  // Not identical any more, and saying so matters because a reader who believes
  // it is identical will compare the two files by position. elev and h_agl were
  // inserted at columns five and six when it became clear that altitude is
  // measured from the mean sphere while href is measured from the runway, and
  // the harness has neither column: its 3-DOF model has no terrain, so its
  // altitude IS its height above the runway and the distinction does not arise
  // there. Compare the two by NAME.
  std::fprintf(file_,
               "t,lat_deg,lon_deg,altitude,elev,h_agl,speed,mach,fpa_deg,drag,bank_deg,"
               "aoa_deg,speedbrake,range_km,cross_km,az_err_deg,dynp,load_g,"
               "d_ref,rng_err,hac_r,hac_trim,e_err,q_min,limiter,phase,leg,"
               "e_state,rng_margin,scale,req_scale,sturn_deg,"
               "bank_cmd,bank_act,aoa_cmd,aoa_act,yaw_err,point_err,nose_vs_vel,slip,href,hdot_ref,vacc,"
               // rwy_end is not the same statement as hac_side and cannot be
               // deduced from it. The selection chooses among FOUR approaches,
               // two thresholds by two sides, and a change of threshold turns
               // the runway frame through a hundred and eighty degrees: the
               // crossrange changes sign, the vehicle reverses at the bank
               // limit, and hac_side can sit unchanged through all of it. A
               // recording carrying only the side shows two changes of mind
               // where there were four.
               // predicted is the ground track the guidance actually plans, around the
               // spiral. Every reference downstream is a function of it and not of the
               // straight range, and reconstructing it by hand from the runway frame
               // failed three times in one session, each time producing a confident and
               // wrong account of a flight. It is cheaper to record it.
               "hac_x,hac_y,hac_r2,brg_hac,tan_off,hdg_want,hac_side,rwy_end,appr_cost,"
               "predicted,veh_x,veh_y,aoa_ceil,"
               "aileron,elevator,rudder,rcs_roll,rcs_pitch,rcs_yaw,"
               "throttle,sb_notch,gear,roll_sat,pitch_sat,vbias,"
               // Appended, not inserted, because every analysis script and the
               // harness read this file by column position.
               //
               // The heading is not derivable from anything else here. Rebuilding
               // it from consecutive latitude and longitude works and is what had
               // to be done to turn a recorded flight back into a scenario, but it
               // is a numerical derivative of two rounded fields and it is worst
               // exactly where the samples are closest together. A recorded state
               // that cannot be turned back into a scenario cannot be replayed.
               "heading_deg,wheelbrake,bank_err,aoa_err,r_dem,p_dem,p_avail,p_int,p_rate,p_share,v_int,"
               // What a STATE is, as opposed to what a trajectory is.
               //
               // A recording without the mass cannot be replayed: every
               // load, every floor and every energy in this project is per
               // unit mass, and the vehicle burns propellant. The 107
               // recordings made before today are replayable only under an
               // assumed constant, and any tool that does so has to print
               // which constant it assumed.
               //
               // wing_load is what Orbiter itself checks this vehicle
               // against - DeltaGlider.cpp:571 damages it outside
               // WINGLOAD_MIN..MAX, -10e3 to +16e3 N/m2 - and until today
               // nothing in this project computed it. lift is Orbiter's
               // own GetLift, VesselAPI.h:2009, the sum over all airfoils,
               // so it is the simulator's answer rather than ours.
               //
               // captured says which reference the terminal area was
               // holding: the glide slope once it has been reached from
               // above, the energy split before that. The two differ by
               // tens of kilometres at long range, so a sample that does
               // not say which was in force cannot be read.
               "mass,lift,wing_load,captured\n");
  oapiWriteLogV("DeorbMFD: flight recorder writing %s", path_.c_str());
}

void FlightRecorder::stop() {
  if (!file_) return;
  std::fclose(file_);
  file_ = nullptr;
  oapiWriteLogV("DeorbMFD: flight recorder closed %s", path_.c_str());
}

void FlightRecorder::sample(const VESSEL *vessel, const Autopilot &autopilot,
                            const VehicleState &state, const Command &command,
                            const EffectorState &effectors, double simt) {
  if (!file_ || !vessel) return;
  if (lastSample_ >= 0.0 && simt - lastSample_ < kSampleInterval) return;
  lastSample_ = simt;

  VESSEL *v = const_cast<VESSEL *>(vessel);
  const nav::NavSolution &nav = autopilot.navSolution();

  // Guidance and terminal diagnostics, taken through the concrete strategies
  // because the profile scale and the alignment geometry are vocabulary of the
  // particular law rather than of the interface.
  double dRef = 0.0, rngErr = 0.0, rngMargin = 0.0, scale = 0.0, reqScale = 0.0;
  double aoaCeil = 0.0;
  double sTurn = 0.0;
  const char *eState = "";
  const auto *dpg =
      dynamic_cast<const guidance::DragProfileGuidance *>(autopilot.guidanceStrategy());
  if (dpg) {
    const guidance::Diagnostics &d = dpg->diagnostics();
    dRef = d.reference;
    rngErr = d.rangeError;
    rngMargin = d.rangeMargin;
    sTurn = d.sTurnAzimuth;
    aoaCeil = d.aoaCeiling * kRadToDeg;
    eState = guidance::energyStateName(d.energyState);
    scale = dpg->rangeSolution().scale;
    reqScale = dpg->rangeSolution().requiredScale;
  }

  double hacR = 0.0, hacTrim = 0.0, eErr = 0.0, qMin = 0.0;
  const char *limiter = "";
  const char *leg = "";
  const auto *taem =
      dynamic_cast<const terminal::TaemTerminal *>(autopilot.terminalStrategy());
  if (taem) {
    const terminal::TerminalState &t = taem->terminalState();
    hacR = t.turnRadius;
    hacTrim = t.turnRadiusTrim;
    eErr = t.energyError;
    qMin = t.minDynPressure;
    limiter = t.limiter;
    leg = terminal::TaemTerminal::legName(taem->leg());
  }

  const double g0 = 9.80665;
  const double load =
      std::sqrt(state.dragAccel * state.dragAccel + state.liftAccel * state.liftAccel) / g0;

  // Vertical channel references, zero unless a TAEM terminal is installed.
  double tHref = 0.0, tHdotRef = 0.0, tVacc = 0.0;
  double tHacX = 0.0, tHacY = 0.0, tHacR = 0.0;
  double tBrgHac = 0.0, tTanOff = 0.0, tHdgWant = 0.0;
  int tHacSide = 0;
  double tPredicted = 0.0, tVehX = 0.0, tVehY = 0.0;
  double tVBias = 0.0;
  if (const auto *taem =
          dynamic_cast<const deorb::terminal::TaemTerminal *>(autopilot.terminalStrategy())) {
    const deorb::terminal::Diagnostics &td = taem->diagnostics();
    tHref = td.referenceAltitude;
    tHdotRef = td.referenceAltitudeRate;
    tVacc = td.verticalAccelCommand;
    tHacX = td.hacCentreX;
    tHacY = td.hacCentreY;
    tHacR = td.hacRadius;
    tBrgHac = td.bearingToHacCentre;
    tTanOff = td.tangentOffset;
    tHdgWant = td.desiredHeading;
    tHacSide = td.hacSide;
    tPredicted = td.predictedRange;
    tVBias = td.verticalAccelBias;
    tVehX = td.vehicleX;
    tVehY = td.vehicleY;
  }

  std::fprintf(file_,
               "%.2f,%.6f,%.6f,%.1f,%.1f,%.1f,%.2f,%.3f,%.3f,%.4f,%.2f,%.2f,%.3f,%.2f,%.2f,"
               "%.2f,%.1f,%.3f,%.4f,%.0f,%.0f,%.0f,%.0f,%.0f,%s,%s,%s,"
               "%s,%.0f,%.3f,%.3f,%.2f,"
               "%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.2f,%.2f,%.1f,%.2f,%.3f,"
               "%.0f,%.0f,%.0f,%.2f,%.2f,%.2f,%d,%d,%.3f,"
               "%.0f,%.0f,%.0f,%.2f,"
               "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,"
               "%.3f,%d,%d,%d,%d,%.4f,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,"
               "%.4f,%.0f,%.0f,%.1f,%d\n",
               simt, state.lat * kRadToDeg, state.lon * kRadToDeg, state.altitude,
               // The datum, and the height that is actually regulated.
               //
               // altitude comes from VESSEL::GetAltitude(), which the SDK header
               // documents as the distance to the centre of the reference body
               // minus the reference body radius - the MEAN SPHERE, not the
               // ground. href is a height above the RUNWAY. Subtracting one from
               // the other, which is the obvious thing to do with two columns
               // named like that, adds the field elevation to every error. It
               // was done all day on 2026-08-27 and turned a mean tracking error
               // of about -2 m into a reported +4 m, with the sign wrong.
               //
               // h_agl is what the guidance regulates, computed the same way it
               // computes it, so h_agl - href is the error and nothing has to be
               // remembered to read the file.
               autopilot.target().elevation,
               state.altitude - autopilot.target().elevation,
               state.groundSpeed, state.mach, state.fpa * kRadToDeg, state.dragAccel,
               // Measured, not commanded. These two columns are named for the
               // quantity, not for the command, and carried the command for
               // most of this project - which is how a rollout that ended with
               // the vehicle on its back was reported as holding zero bank, and
               // how a touchdown attitude was quoted all morning from a number
               // the vehicle never had. The command is still recorded, under
               // bank_cmd and aoa_cmd, where its name says so.
               state.bank * kRadToDeg, v->GetAOA() * kRadToDeg, command.speedbrake,
               nav.rangeToGo / 1000.0, nav.crossrange / 1000.0, nav.azimuthError * kRadToDeg,
               state.dynPressure, load, dRef, rngErr, hacR, hacTrim, eErr, qMin, limiter,
               deorb::phaseName(autopilot.phase()), leg,
               eState, rngMargin, scale, reqScale, sTurn * kRadToDeg,
               command.bank * kRadToDeg, state.bank * kRadToDeg,
               command.aoa * kRadToDeg, v->GetAOA() * kRadToDeg,
               effectors.yawError * kRadToDeg, effectors.pointingError * kRadToDeg,
               noseAgainstVelocity(v) * kRadToDeg,
               v->GetSlipAngle() * kRadToDeg, tHref, tHdotRef, tVacc,
               tHacX, tHacY, tHacR, tBrgHac * kRadToDeg, tTanOff * kRadToDeg,
               tHdgWant * kRadToDeg, tHacSide, autopilot.approach().runwayEnd,
               autopilot.approach().cost, tPredicted, tVehX, tVehY, aoaCeil,
               effectors.aileron, effectors.elevator, effectors.rudder,
               effectors.rcsRoll, effectors.rcsPitch, effectors.rcsYaw,
               effectors.throttle, effectors.speedbrakeNotch, effectors.gearDown ? 1 : 0,
               effectors.rollSaturated ? 1 : 0, effectors.pitchSaturated ? 1 : 0,
               tVBias,
               state.heading * kRadToDeg, effectors.wheelBrake,
               // The roll loop's error and demand, and the pitch loop's error.
               // All three were computed every step and published nowhere, and
               // the absence of any roll or yaw telemetry is precisely what made
               // a growing yaw oscillation on the runway undiagnosable today
               // until the recorder itself was changed.
               effectors.bankError * kRadToDeg, effectors.aoaError * kRadToDeg,
               effectors.rollRateDemand,
               effectors.pitchDemand, effectors.pitchAvail,
               effectors.pitchIntegral, effectors.pitchRate, effectors.pitchAeroShare,
               autopilot.terminalStrategy()
                   ? autopilot.terminalStrategy()->diagnostics().verticalIntegral
                   : 0.0,
               state.mass, vessel->GetLift(),
               autopilot.profile().referenceArea > 0.0
                   ? vessel->GetLift() / autopilot.profile().referenceArea
                   : 0.0,
               autopilot.terminalStrategy()
                   ? (autopilot.terminalStrategy()->diagnostics().captured ? 1 : 0)
                   : 0);
}

}  // namespace adapter
}  // namespace deorb

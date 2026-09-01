#include "deorb/adapter/FlightRecorder.h"

#include <windows.h>

#include <cmath>
#include <string>
#include <cstdio>
#include <fstream>

#include "Orbitersdk.h"
#include "deorb/adapter/Install.h"
#include "deorb/core/guidance/DragProfileGuidance.h"
#include "deorb/core/plan/FlightPlan.h"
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

// Wall clock since the recording began.
//
// Recorded because the alternative is inference, and the inference was wrong.
// Whether a batch run really receives the time acceleration it asks for is a
// question about the ratio of simulated to real time, and nothing else answers
// it: the step in the log could as easily be an intra-frame subsample as a
// frame interval, and reading a rate out of it assumes which one it is. One
// column removes the assumption.
double wallClockSeconds() {
  LARGE_INTEGER f, t;
  if (!QueryPerformanceFrequency(&f) || !QueryPerformanceCounter(&t)) return 0.0;
  return f.QuadPart > 0 ? static_cast<double>(t.QuadPart) / static_cast<double>(f.QuadPart)
                        : 0.0;
}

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
  wallStart_ = wallClockSeconds();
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
               //
               // The capture zone, every sample. zone_lo and zone_hi are the
               // heights at the vehicle's own position, on its own heading, at
               // its own speed, from which the terminal phase could still land;
               // zone_in says whether it is between them. An empty window - no
               // height here works at all - writes both bounds as zero.
               //
               // Recorded from before anything acts on it, so that when the
               // handover moves onto zone_in there is a history of what it
               // would have said on flights already flown.
               "mass,lift,wing_load,captured,simdt,wall,plan_to_go,plan_dh,plan_dv,plan_dcross,"
               //
               // The osculating orbit, every sample. peri and apo are the
               // perigee and apogee altitudes of the orbit the vehicle is on at
               // that instant, and together they say whether the entry is
               // CAPTURED: a perigee inside the atmosphere is not enough on its
               // own, because if the pass removes too little energy before
               // perigee then the apogee after it is still outside and the
               // vehicle leaves. Reconstructing the pair by hand from a
               // recording is what this replaces - and doing that with the
               // ground speed instead of the inertial one, which is the easy
               // mistake, puts the perigee hundreds of kilometres underground
               // and hides the case entirely.
               "ang_rate,zone_lo,zone_hi,zone_in,peri,apo,"
               // The roll loop, which until now published nothing but
               // its own demand. Three flights were spent guessing at the
               // axis that turned out to be holding the vehicle over.
               "r_avail,r_int,r_rate,"
               // The lateral corridor: where the vehicle is across the aim
               // line, the corridor half width, how far ahead the reversal
               // leads, which way the sign is set, and whether a reversal is
               // due at this instant.
               "aim_cross,aim_corr,aim_lead,aim_exc,bank_sign,rev_pend,lat_pos,"
               // THE ROUTE, which had none of these when it first flew and
               // could therefore not be diagnosed from a recording at all -
               // the same gap that hid the roll integral and the lateral
               // corridor before it. rt_ok says a route exists, rt_adm whether
               // the selection found it admissible, rt_leg which leg is being
               // flown, rt_cross the offset from it, rt_bank what the tracker
               // wants, rt_rem how much route is left, rt_join where it meets
               // the slope, rt_band where the energy sits in the route's own
               // band, and rt_lo and rt_hi the band itself.
               "rt_ok,rt_adm,rt_ent,rt_leg,rt_cross,rt_bank,rt_ff,rt_rem,rt_join,"
               "rt_len,rt_band,rt_lo,rt_hi,rt_brake,rt_aoa,rt_final\n");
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
                            const EffectorState &effectors, double simt,
                            double simdt) {
  if (!file_ || !vessel) return;
  if (lastSample_ >= 0.0 && simt - lastSample_ < kSampleInterval) return;
  lastSample_ = simt;

  // Stop the moment the state stops being a number.
  //
  // Orbiter returns a non-finite state after some ground contacts - measured
  // 2026-08-29, a vehicle that struck terrain 1522 km from the runway at 66 m/s
  // with h_agl at -56 m, and every field went -nan(ind) on the next frame while
  // range_km jumped to 20015. The recorder went on writing those rows for
  // another 461 samples.
  //
  // A NaN in a recording is worse than a missing recording, because every
  // reader downstream either crashes on it or silently propagates it into a
  // conclusion. Stopping here keeps the file readable up to the last sample
  // that meant anything, which is also the last sample worth reading.
  if (!std::isfinite(state.altitude) || !std::isfinite(state.groundSpeed) ||
      !std::isfinite(state.lat) || !std::isfinite(state.lon)) {
    if (!stateWentBad_) {
      stateWentBad_ = true;
      oapiWriteLogV("DeorbMFD: vehicle state is not finite at t=%.2f, recording stopped", simt);
      std::fflush(file_);
    }
    return;
  }

  VESSEL *v = const_cast<VESSEL *>(vessel);
  const nav::NavSolution &nav = autopilot.navSolution();

  double perigee = 0.0, apogee = 0.0;
  nav::osculatingOrbit(state, autopilot.planet(), perigee, apogee);
  const plan::BoundaryState *planTarget = autopilot.flightPlan().nextBoundary(nav.rangeToGo);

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

  // The lateral channel's own state. It was drawn on the MFD and written
  // nowhere, so the one loop that decides where the vehicle ends up across its
  // track could not be read back from any recording - the same gap that hid the
  // roll integral, on the loop that inherited the suspicion from it.
  // The route's own state, published by the autopilot rather than rebuilt
  // here, so what is recorded is what the guidance was handed.
  const deorb::plan::Route &rt = autopilot.route();
  const deorb::terminal::RouteTrackerState &rtt = autopilot.routeTracking();
  const deorb::terminal::RouteEnergyState &rte = autopilot.routeEnergy();

  double aimCross = 0.0, aimCorr = 0.0, aimLead = 0.0, aimExc = 0.0;
  int bankSign = 0, revPending = 0, posLaw = 0;
  if (dpg) {
    const guidance::Diagnostics &d = dpg->diagnostics();
    aimCross = d.aimCrossTrack;
    aimCorr = d.aimCorridor;
    aimLead = d.aimLead;
    aimExc = d.aimExcursion;
    bankSign = d.bankSign;
    revPending = d.lateralReversalPending ? 1 : 0;
    posLaw = d.lateralPositionLaw ? 1 : 0;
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
               "%.4f,%.0f,%.0f,%.1f,%d,%.5f,%.3f,%.1f,%.1f,%.1f,%.1f,%.5f,%.0f,%.0f,%d,%.0f,%.0f,%.5f,%.5f,%.5f,%.0f,%.0f,%.0f,%.0f,%d,%d,%d,%d,%d,%d,%d,%.0f,%.4f,%.4f,%.0f,%.0f,%.0f,%.4f,%.0f,%.0f,%.3f,%.2f,%d\n",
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
               // Negated, so that bank_cmd and bank_act are the same quantity
               // and their difference is the tracking error a reader will take
               // it for.
               //
               // They were not. command.bank is published by the guidance in its
               // own convention and takes no part in flying the vehicle - the
               // attitude is built from command.attitudeNose and
               // command.attitudeUp a few lines into Effectors::holdAttitude -
               // while state.bank is Orbiter's own GetBank(). Nothing forced the
               // two to agree and they did not.
               //
               // Measured on the rendered entry of 2026-08-29, 11059 samples
               // above 20 km with more than five degrees commanded: the
               // correlation between the two columns is -0.9979, it is +0.9979
               // against the negated column, and the signs disagree in 100 per
               // cent of samples. The loop itself is closed and healthy -
               // bank_err has mean and median +0.00 - so this was never a flight
               // defect, only a recording that could not be read.
               //
               // The negation does not explain the mean magnitudes either -
               // 47.4 commanded against 52.5 held, the vehicle sitting about ten
               // per cent past its command - and that was left open here as
               // "either lag or overshoot". Measured on 2026-08-31 and it is
               // neither.
               //
               // The ratio held over command, taken only where the command is
               // past 20 degrees and the loop's own error is inside 5 degrees,
               // sorted by angle of attack over one entry:
               //
               //     0-10 deg    1.007        20-30 deg   1.029
               //    10-20 deg    1.019        36-45 deg   1.074
               //
               // It scales with the angle of attack, which is what it must if
               // the two columns are different angles rather than the same angle
               // at different times. They are. command.bank turns the LIFT
               // direction about the velocity vector - Autopilot.cpp,
               // aerodynamicAttitude - so it is the aerodynamic bank, and its
               // cosine is the vertical lift the guidance is asking for.
               // state.bank is Orbiter's GetBank(), the airframe's roll about
               // its own long axis against the local horizon, and with the nose
               // forty degrees up that is a different angle. Nothing lags and
               // nothing overshoots; the guidance gets the vertical lift it
               // asks for. Only the pair of columns is misleading, and it is
               // misleading exactly when the nose is high.
               -command.bank * kRadToDeg, state.bank * kRadToDeg,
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
                   : 0,
               simdt, wallClockSeconds() - wallStart_,
               // The boundary the plan says the vehicle is flying towards, and
               // the gap to it in each of the three quantities a boundary
               // states. Null before engagement and on a plan that did not
               // close, so every use is guarded rather than defaulted: a plan
               // that does not exist must not read as a plan that agrees.
               //
               // The same four definitions the harness recorder uses, so the
               // two files stay comparable by column NAME. That mattered less
               // while both existed and matters more now that the 3-DOF harness
               // is withdrawn and these are the only recordings there will be.
               planTarget ? planTarget->rangeToGo : 0.0,
               planTarget ? state.altitude - autopilot.target().elevation - planTarget->height
                          : 0.0,
               planTarget ? state.groundSpeed - planTarget->speed : 0.0,
               planTarget ? nav.crossrange - planTarget->crossTrack : 0.0,
               effectors.angularRate * kRadToDeg,
               autopilot.zoneWindow().open() ? autopilot.zoneWindow().heightLow : 0.0,
               autopilot.zoneWindow().open() ? autopilot.zoneWindow().heightHigh : 0.0,
               autopilot.inCaptureZone() ? 1 : 0, perigee, apogee,
               // Roll authority, the integrator state and the measured body
               // rate. Without these three the flat 41 degree bank error of
               // 2026-08-31 could not be attributed to anything.
               effectors.rollAvail, effectors.rollIntegral, effectors.rollRate,
               aimCross, aimCorr, aimLead, aimExc, bankSign, revPending, posLaw,
               rt.valid ? 1 : 0, rt.admissible ? 1 : 0, rt.pricedAsEntry ? 1 : 0,
               rtt.valid ? static_cast<int>(rtt.leg) : -1, rtt.crossTrack,
               rtt.commandedBank, rtt.feedForwardBank, rtt.remaining, rt.joinDistance,
               rt.totalLength, rt.bandPosition, rt.dissipationLeast, rt.dissipationMost,
               rte.speedbrake, rte.aoa * kRadToDeg, rtt.onFinalTurn ? 1 : 0);
}

}  // namespace adapter
}  // namespace deorb

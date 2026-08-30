#include "deorb/core/VehicleProfile.h"

#include <algorithm>
#include <cmath>
#include <istream>
#include <limits>
#include <map>
#include <set>
#include <sstream>

namespace deorb {

namespace {

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

std::string trim(const std::string &s) {
  const auto first = s.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) return {};
  const auto last = s.find_last_not_of(" \t\r\n");
  return s.substr(first, last - first + 1);
}

bool parseDouble(const std::string &text, double &out) {
  std::istringstream is(text);
  double v = 0.0;
  is >> v;
  if (!is) return false;
  std::string rest;
  is >> rest;
  if (!rest.empty()) return false;
  out = v;
  return true;
}

bool strictlyAscending(const std::vector<double> &axis) {
  for (std::size_t i = 1; i < axis.size(); ++i) {
    if (!(axis[i] > axis[i - 1])) return false;
  }
  return true;
}

// Index of the interval containing x, plus the interpolation fraction. Clamps
// at both ends so the edge value holds outside the grid.
void bracket(const std::vector<double> &axis, double x, std::size_t &lo, std::size_t &hi,
             double &fraction) {
  if (axis.size() == 1 || x <= axis.front()) {
    lo = hi = 0;
    fraction = 0.0;
    return;
  }
  if (x >= axis.back()) {
    lo = hi = axis.size() - 1;
    fraction = 0.0;
    return;
  }
  hi = 1;
  while (hi < axis.size() && axis[hi] < x) ++hi;
  lo = hi - 1;
  const double span = axis[hi] - axis[lo];
  fraction = span > 0.0 ? (x - axis[lo]) / span : 0.0;
}

void requireFinite(const char *key, double value, std::vector<std::string> &missing) {
  if (!std::isfinite(value) || value == 0.0) missing.emplace_back(key);
}

}  // namespace

bool AeroTable::set(std::vector<double> mach, std::vector<double> aoa, std::vector<double> cl,
                    std::vector<double> cd, std::string &error) {
  if (mach.empty() || aoa.empty()) {
    error = "aero table has no rows";
    return false;
  }
  if (!strictlyAscending(mach)) {
    error = "aero mach axis is not strictly ascending";
    return false;
  }
  if (!strictlyAscending(aoa)) {
    error = "aero angle of attack axis is not strictly ascending";
    return false;
  }
  const std::size_t expected = mach.size() * aoa.size();
  if (cl.size() != expected || cd.size() != expected) {
    error = "aero table is not a complete rectangular grid";
    return false;
  }
  mach_ = std::move(mach);
  aoa_ = std::move(aoa);
  cl_ = std::move(cl);
  cd_ = std::move(cd);
  error.clear();
  return true;
}

double AeroTable::sample(const std::vector<double> &values, double mach, double aoa) const {
  if (empty()) return 0.0;

  std::size_t m0 = 0, m1 = 0, a0 = 0, a1 = 0;
  double fm = 0.0, fa = 0.0;
  bracket(mach_, mach, m0, m1, fm);
  bracket(aoa_, aoa, a0, a1, fa);

  const std::size_t stride = mach_.size();
  const double v00 = values[a0 * stride + m0];
  const double v10 = values[a0 * stride + m1];
  const double v01 = values[a1 * stride + m0];
  const double v11 = values[a1 * stride + m1];

  const double low = v00 + fm * (v10 - v00);
  const double high = v01 + fm * (v11 - v01);
  return low + fa * (high - low);
}

double AeroTable::lift(double mach, double aoa) const { return sample(cl_, mach, aoa); }
double AeroTable::drag(double mach, double aoa) const { return sample(cd_, mach, aoa); }

double AeroTable::aoaForLift(double mach, double cl) const {
  if (empty()) return 0.0;

  // Find the peak of the lift curve at this Mach and search below it only. Past
  // the peak a given lift coefficient has two solutions, and the high-alpha one
  // is the wrong side of the stall.
  std::size_t peak = 0;
  double peakLift = lift(mach, aoa_[0]);
  for (std::size_t i = 1; i < aoa_.size(); ++i) {
    const double value = lift(mach, aoa_[i]);
    if (value > peakLift) {
      peakLift = value;
      peak = i;
    }
  }

  if (cl >= peakLift) return aoa_[peak];
  if (cl <= lift(mach, aoa_.front())) return aoa_.front();

  for (std::size_t i = 1; i <= peak; ++i) {
    const double low = lift(mach, aoa_[i - 1]);
    const double high = lift(mach, aoa_[i]);
    if (cl <= high) {
      const double span = high - low;
      if (span <= 0.0) return aoa_[i];
      const double f = (cl - low) / span;
      return aoa_[i - 1] + f * (aoa_[i] - aoa_[i - 1]);
    }
  }
  return aoa_[peak];
}

double AeroTable::maxLift(double mach) const {
  if (empty()) return 0.0;

  // Walk the whole angle of attack axis rather than assuming the peak sits at
  // the top of it. Tables that stop before the peak and tables that carry the
  // post-stall fall-off both have to give the same answer.
  double peak = lift(mach, aoa_.front());
  for (std::size_t i = 1; i < aoa_.size(); ++i) {
    peak = std::max(peak, lift(mach, aoa_[i]));
  }
  return peak;
}

double AeroTable::liftToDrag(double mach, double aoa) const {
  const double cd = drag(mach, aoa);
  if (cd <= 0.0) return 0.0;
  return lift(mach, aoa) / cd;
}

bool PitchAuthorityTable::set(std::vector<double> aoa, std::vector<double> q,
                              std::string &error) {
  if (aoa.empty() || aoa.size() != q.size()) {
    error = "pitch authority table needs one dynamic pressure per angle of attack";
    return false;
  }
  for (std::size_t i = 1; i < aoa.size(); ++i) {
    if (!(aoa[i] > aoa[i - 1])) {
      error = "pitch authority table angles of attack are not strictly ascending";
      return false;
    }
  }
  for (double v : q) {
    if (!(v > 0.0)) {
      error = "pitch authority table has a limit that is not positive";
      return false;
    }
  }
  aoa_ = std::move(aoa);
  q_ = std::move(q);
  return true;
}

double PitchAuthorityTable::limit(double aoa) const {
  if (aoa_.empty()) return 0.0;
  if (aoa <= aoa_.front()) return q_.front();
  if (aoa >= aoa_.back()) return q_.back();
  const auto it = std::upper_bound(aoa_.begin(), aoa_.end(), aoa);
  const std::size_t hi = static_cast<std::size_t>(it - aoa_.begin());
  const std::size_t lo = hi - 1;
  const double span = aoa_[hi] - aoa_[lo];
  const double f = span > 0.0 ? (aoa - aoa_[lo]) / span : 0.0;
  return q_[lo] + f * (q_[hi] - q_[lo]);
}

double VehicleProfile::rcsRollAccel(double mass) const {
  if (mass <= 0.0 || rollInertiaPerMass <= 0.0) return 0.0;
  return rcsRollTorque / (mass * rollInertiaPerMass);
}

double VehicleProfile::aileronRollAccel(double mass, double dynPressure) const {
  if (mass <= 0.0 || rollInertiaPerMass <= 0.0 || dynPressure <= 0.0) return 0.0;
  return aileronRollTorquePerPa * dynPressure / (mass * rollInertiaPerMass);
}

bool VehicleProfile::validate(std::vector<std::string> &missing) const {
  if (name.empty()) missing.emplace_back("name");
  requireFinite("reference_area", referenceArea, missing);
  requireFinite("entry_aoa_deg", entryAoa, missing);
  requireFinite("entry_aoa_end_mach", entryAoaEndMach, missing);
  requireFinite("entry_aoa_hold_mach", entryAoaHoldMach, missing);
  requireFinite("entry_bank_authority_deg", entryBankAuthority, missing);
  requireFinite("taem_aoa_deg", taemAoa, missing);
  requireFinite("max_dynamic_pressure", maxDynPressure, missing);
  requireFinite("hold_dyn_pressure_at_entry_aoa", holdDynPressure, missing);
  requireFinite("max_wing_load", maxWingLoad, missing);

  // The approach geometry, which was neither NaN-initialised nor validated.
  //
  // Every other key is set to NaN before parsing and checked afterwards, so a
  // missing one is named at load. These eight were in neither list, so a profile
  // without them loaded silently with each of them zero - and zero is a legal,
  // catastrophic value for most: a flare entry height of zero, an aim point on
  // the threshold, a glide slope of nought degrees. This is exactly how
  // flareAltitude cost a day, a field six places read that nobody assigned, and
  // the lesson was written down without the mechanism being closed.
  requireFinite("outer_slope_fraction", outerSlopeFraction, missing);
  requireFinite("outer_glide_slope_deg", outerGlideSlopeDeg, missing);
  requireFinite("inner_glide_slope_deg", innerGlideSlopeDeg, missing);
  requireFinite("steep_aim_point", steepAim, missing);
  requireFinite("touchdown_aim_point", touchdownAim, missing);
  requireFinite("flare_entry_height", flareEntryHeight, missing);
  requireFinite("entry_fpa_steepest_deg", entryFpaSteepest, missing);
  requireFinite("entry_fpa_shallowest_deg", entryFpaShallowest, missing);
  requireFinite("max_load_factor", maxLoadFactor, missing);
  requireFinite("max_bank_deg", maxBankAngle, missing);
  requireFinite("max_bank_rate_dps", maxBankRate, missing);
  requireFinite("rcs_roll_torque", rcsRollTorque, missing);
  requireFinite("roll_inertia_per_mass", rollInertiaPerMass, missing);
  requireFinite("pitch_inertia_per_mass", pitchInertiaPerMass, missing);
  requireFinite("yaw_inertia_per_mass", yawInertiaPerMass, missing);
  requireFinite("cross_section_y", crossSectionY, missing);
  requireFinite("rot_drag_pitch", rotDragPitch, missing);
  requireFinite("rot_drag_yaw", rotDragYaw, missing);
  requireFinite("rot_drag_roll", rotDragRoll, missing);
  requireFinite("aileron_roll_torque_per_pa", aileronRollTorquePerPa, missing);
  requireFinite("elevator_pitch_torque_per_pa", elevatorPitchTorquePerPa, missing);
  requireFinite("rudder_yaw_torque_per_pa", rudderYawTorquePerPa, missing);
  requireFinite("rcs_pitch_torque", rcsPitchTorque, missing);
  requireFinite("rcs_yaw_torque", rcsYawTorque, missing);
  requireFinite("effector_handover_dynp", effectorHandoverDynP, missing);
  requireFinite("speedbrake_drag_area", speedbrakeDragArea, missing);
  requireFinite("gear_drag_area", gearDragArea, missing);
  requireFinite("max_landing_pitch_deg", maxLandingPitch, missing);
  requireFinite("max_landing_bank_deg", maxLandingBank, missing);
  requireFinite("approach_bank_limit_deg", approachBankLimit, missing);
  requireFinite("approach_bank_limit_altitude", approachBankAltitude, missing);
  requireFinite("approach_speed", approachSpeed, missing);
  requireFinite("touchdown_speed", touchdownSpeed, missing);
  requireFinite("wheel_brake_speed", wheelBrakeSpeed, missing);
  requireFinite("gear_down_altitude", gearDownAltitude, missing);
  if (aero.empty()) missing.emplace_back("[aero]");
  guidance.validate(missing);
  return missing.empty();
}

bool loadVehicleProfile(std::istream &in, VehicleProfile &profile, std::string &error) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  profile = VehicleProfile{};
  profile.referenceArea = nan;
  profile.entryAoa = nan;
  profile.entryAoaEndMach = nan;
  profile.taemAoa = nan;
  profile.maxDynPressure = nan;
  profile.minDynPressure = 0.0;
  profile.minLoadFactor = 0.0;
  profile.minWingLoad = 0.0;
  profile.finalStraightMargin = 2000.0;
  profile.holdDynPressure = nan;
  profile.maxWingLoad = nan;
  profile.outerSlopeFraction = nan;
  profile.outerGlideSlopeDeg = nan;
  profile.innerGlideSlopeDeg = nan;
  profile.steepAim = nan;
  profile.touchdownAim = nan;
  profile.flareEntryHeight = nan;
  profile.entryFpaSteepest = nan;
  profile.entryFpaShallowest = nan;
  profile.maxLoadFactor = nan;
  profile.maxBankAngle = nan;
  profile.maxBankRate = nan;
  profile.rcsRollTorque = nan;
  profile.rollInertiaPerMass = nan;
  profile.pitchInertiaPerMass = nan;
  profile.yawInertiaPerMass = nan;
  profile.crossSectionY = nan;
  profile.rotDragPitch = nan;
  profile.rotDragYaw = nan;
  profile.rotDragRoll = nan;
  profile.aileronRollTorquePerPa = nan;
  profile.elevatorPitchTorquePerPa = nan;
  profile.rudderYawTorquePerPa = nan;
  profile.rcsPitchTorque = nan;
  profile.rcsYawTorque = nan;
  profile.effectorHandoverDynP = nan;
  profile.speedbrakeDragArea = nan;
  profile.gearDragArea = nan;
  profile.maxLandingPitch = nan;
  profile.maxLandingBank = nan;
  profile.approachBankLimit = nan;
  profile.approachBankAltitude = nan;
  profile.approachSpeed = nan;
  profile.touchdownSpeed = nan;
  profile.wheelBrakeSpeed = nan;
  profile.gearDownAltitude = nan;

  // The guidance gains get the same treatment: no key, no flight.
  GuidanceParams &g = profile.guidance;
  g.preentryDragThreshold = nan;
  g.profileAggressiveness = nan;
  g.taemVelocity = nan;
  g.dragGain = nan;
  g.altRateGain = nan;
  g.azimuthDeadbandHigh = nan;
  g.azimuthDeadbandLow = nan;
  g.azimuthDeadbandHighV = nan;
  g.azimuthDeadbandLowV = nan;
  g.minProfileScale = nan;
  g.maxProfileScale = nan;
  g.crossrangeMargin = nan;
  g.profileScaleRate = nan;

  // Collected first, then turned into a grid, so the file may list rows in any
  // order and duplicates can be reported rather than silently overwritten.
  struct Cell {
    double cl;
    double cd;
    int line;
  };
  std::map<std::pair<double, double>, Cell> cells;  // key: (aoa [rad], mach)
  std::set<double> machValues;
  std::set<double> aoaValues;

  std::string line;
  int lineNo = 0;
  enum class Section { Vehicle, Aero, Guidance, PitchAuthority };
  std::vector<double> holdAoa;
  std::vector<double> holdQ;
  Section section = Section::Vehicle;

  while (std::getline(in, line)) {
    ++lineNo;
    const auto hash = line.find('#');
    if (hash != std::string::npos) line.erase(hash);
    const std::string text = trim(line);
    if (text.empty()) continue;

    if (text.front() == '[') {
      if (text == "[aero]") {
        section = Section::Aero;
        continue;
      }
      if (text == "[guidance]") {
        section = Section::Guidance;
        continue;
      }
      if (text == "[pitch_authority]") {
        section = Section::PitchAuthority;
        continue;
      }
      error = "line " + std::to_string(lineNo) + ": unknown section " + text;
      return false;
    }

    if (section == Section::Aero) {
      std::istringstream row(text);
      double mach = 0.0, aoaDeg = 0.0, cl = 0.0, cd = 0.0;
      if (!(row >> mach >> aoaDeg >> cl >> cd)) {
        error = "line " + std::to_string(lineNo) + ": expected 'mach aoa_deg cl cd' in [aero]";
        return false;
      }
      const double aoa = aoaDeg * kDegToRad;
      const auto key = std::make_pair(aoa, mach);
      const auto existing = cells.find(key);
      if (existing != cells.end()) {
        error = "line " + std::to_string(lineNo) + ": duplicate aero row, first seen on line " +
                std::to_string(existing->second.line);
        return false;
      }
      cells[key] = Cell{cl, cd, lineNo};
      machValues.insert(mach);
      aoaValues.insert(aoa);
      continue;
    }

    if (section == Section::PitchAuthority) {
      std::istringstream row(text);
      double aoaDeg = 0.0, q = 0.0;
      if (!(row >> aoaDeg >> q)) {
        error = "line " + std::to_string(lineNo) +
                ": expected 'aoa_deg hold_pa' in [pitch_authority]";
        return false;
      }
      holdAoa.push_back(aoaDeg * kDegToRad);
      holdQ.push_back(q);
      continue;
    }

    const auto eq = text.find('=');
    if (eq == std::string::npos) {
      error = "line " + std::to_string(lineNo) + ": expected 'key = value'";
      return false;
    }
    const std::string key = trim(text.substr(0, eq));
    const std::string value = trim(text.substr(eq + 1));

    if (key == "name") {
      profile.name = value;
      continue;
    }

    double v = 0.0;
    if (!parseDouble(value, v)) {
      error = "line " + std::to_string(lineNo) + ": '" + value + "' is not a number";
      return false;
    }

    if (section == Section::Guidance) {
      GuidanceParams &g = profile.guidance;
      if (key == "preentry_drag_threshold") g.preentryDragThreshold = v;
      else if (key == "profile_aggressiveness") g.profileAggressiveness = v;
      else if (key == "taem_velocity") g.taemVelocity = v;
      else if (key == "drag_gain") g.dragGain = v;
      else if (key == "altrate_gain") g.altRateGain = v;
      else if (key == "lateral_corridor") g.lateralCorridor = v;
      else if (key == "azimuth_deadband_high_deg") g.azimuthDeadbandHigh = v * kDegToRad;
      else if (key == "azimuth_deadband_low_deg") g.azimuthDeadbandLow = v * kDegToRad;
      else if (key == "azimuth_deadband_high_velocity") g.azimuthDeadbandHighV = v;
      else if (key == "azimuth_deadband_low_velocity") g.azimuthDeadbandLowV = v;
      else if (key == "min_profile_scale") g.minProfileScale = v;
      else if (key == "max_profile_scale") g.maxProfileScale = v;
      else if (key == "crossrange_margin") g.crossrangeMargin = v;
      else if (key == "profile_scale_rate") g.profileScaleRate = v;
      else {
        error = "line " + std::to_string(lineNo) + ": unknown key '" + key +
                "' in [guidance]";
        return false;
      }
      continue;
    }

    if (key == "reference_area") profile.referenceArea = v;
    else if (key == "entry_aoa_deg") profile.entryAoa = v * kDegToRad;
    else if (key == "entry_aoa_end_mach") profile.entryAoaEndMach = v;
    else if (key == "entry_aoa_hold_mach") profile.entryAoaHoldMach = v;
    else if (key == "entry_bank_authority_deg") profile.entryBankAuthority = v * kDegToRad;
    else if (key == "taem_aoa_deg") profile.taemAoa = v * kDegToRad;
    else if (key == "max_dynamic_pressure") profile.maxDynPressure = v;
    else if (key == "min_dynamic_pressure") profile.minDynPressure = v;
    else if (key == "min_load_factor") profile.minLoadFactor = v;
    else if (key == "min_wing_load") profile.minWingLoad = v;
    else if (key == "final_straight_margin") profile.finalStraightMargin = v;
    else if (key == "hold_dyn_pressure_at_entry_aoa") profile.holdDynPressure = v;
    else if (key == "max_wing_load") profile.maxWingLoad = v;
    else if (key == "max_load_factor") profile.maxLoadFactor = v;
    else if (key == "max_bank_deg") profile.maxBankAngle = v * kDegToRad;
    else if (key == "max_bank_rate_dps") profile.maxBankRate = v * kDegToRad;
    else if (key == "rcs_roll_torque") profile.rcsRollTorque = v;
    else if (key == "roll_inertia_per_mass") profile.rollInertiaPerMass = v;
    else if (key == "pitch_inertia_per_mass") profile.pitchInertiaPerMass = v;
    else if (key == "yaw_inertia_per_mass") profile.yawInertiaPerMass = v;
    else if (key == "cross_section_y") profile.crossSectionY = v;
    else if (key == "rot_drag_pitch") profile.rotDragPitch = v;
    else if (key == "rot_drag_yaw") profile.rotDragYaw = v;
    else if (key == "rot_drag_roll") profile.rotDragRoll = v;
    else if (key == "aileron_roll_torque_per_pa") profile.aileronRollTorquePerPa = v;
    else if (key == "elevator_pitch_torque_per_pa") profile.elevatorPitchTorquePerPa = v;
    else if (key == "rudder_yaw_torque_per_pa") profile.rudderYawTorquePerPa = v;
    else if (key == "rcs_pitch_torque") profile.rcsPitchTorque = v;
    else if (key == "rcs_yaw_torque") profile.rcsYawTorque = v;
    else if (key == "effector_handover_dynp") profile.effectorHandoverDynP = v;
    else if (key == "speedbrake_drag_area") profile.speedbrakeDragArea = v;
    else if (key == "gear_drag_area") profile.gearDragArea = v;
    else if (key == "ground_drag_area") profile.groundDragArea = v;
    else if (key == "wheel_brake_force") profile.wheelBrakeForce = v;
    else if (key == "rolling_friction") profile.rollingFriction = v;
    else if (key == "max_landing_pitch_deg") profile.maxLandingPitch = v * kDegToRad;
    else if (key == "max_landing_bank_deg") profile.maxLandingBank = v * kDegToRad;
    else if (key == "approach_bank_limit_deg") profile.approachBankLimit = v * kDegToRad;
    else if (key == "approach_bank_limit_altitude") profile.approachBankAltitude = v;
    else if (key == "approach_speed") profile.approachSpeed = v;
    else if (key == "outer_slope_fraction") profile.outerSlopeFraction = v;
    else if (key == "outer_glide_slope_deg") profile.outerGlideSlopeDeg = v;
    else if (key == "inner_glide_slope_deg") profile.innerGlideSlopeDeg = v;
    else if (key == "touchdown_aim_point") profile.touchdownAim = v;
    else if (key == "steep_aim_point") profile.steepAim = v;
    else if (key == "flare_entry_height") profile.flareEntryHeight = v;
    else if (key == "entry_fpa_steepest_deg") profile.entryFpaSteepest = v * kDegToRad;
    else if (key == "entry_fpa_shallowest_deg") profile.entryFpaShallowest = v * kDegToRad;
    else if (key == "touchdown_speed") profile.touchdownSpeed = v;
    else if (key == "wheel_brake_speed") profile.wheelBrakeSpeed = v;
    else if (key == "gear_down_altitude") profile.gearDownAltitude = v;
    else {
      error = "line " + std::to_string(lineNo) + ": unknown key '" + key + "'";
      return false;
    }
  }

  if (cells.empty()) {
    error.clear();
    return true;  // an empty profile parses; validate() reports what is missing
  }

  const std::vector<double> machAxis(machValues.begin(), machValues.end());
  const std::vector<double> aoaAxis(aoaValues.begin(), aoaValues.end());
  std::vector<double> cl;
  std::vector<double> cd;
  cl.reserve(machAxis.size() * aoaAxis.size());
  cd.reserve(machAxis.size() * aoaAxis.size());

  for (const double aoa : aoaAxis) {
    for (const double mach : machAxis) {
      const auto it = cells.find(std::make_pair(aoa, mach));
      if (it == cells.end()) {
        std::ostringstream os;
        os << "[aero] grid is incomplete: no row for mach " << mach << " at aoa "
           << aoa / kDegToRad << " deg";
        error = os.str();
        return false;
      }
      cl.push_back(it->second.cl);
      cd.push_back(it->second.cd);
    }
  }

  if (!profile.aero.set(machAxis, aoaAxis, std::move(cl), std::move(cd), error)) return false;

  // Optional. A profile written before the curve existed carries only the single
  // number at the entry attitude, and DragProfile falls back to it.
  if (!holdAoa.empty() &&
      !profile.pitchAuthority.set(std::move(holdAoa), std::move(holdQ), error)) {
    return false;
  }

  error.clear();
  return true;
}

}  // namespace deorb

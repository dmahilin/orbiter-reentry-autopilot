#include "deorb/core/VehicleProfile.h"

#include <algorithm>
#include <cmath>
#include <istream>
#include <limits>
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

// Linear interpolation over the Mach-sorted table, clamped at both ends.
// Extrapolating aerodynamic coefficients past measured data invents numbers,
// so the table ends hold.
double interpolate(const std::vector<AeroPoint> &table, double mach,
                   double AeroPoint::*field) {
  if (table.empty()) return 0.0;
  if (mach <= table.front().mach) return table.front().*field;
  if (mach >= table.back().mach) return table.back().*field;
  for (std::size_t i = 1; i < table.size(); ++i) {
    if (mach <= table[i].mach) {
      const AeroPoint &a = table[i - 1];
      const AeroPoint &b = table[i];
      const double span = b.mach - a.mach;
      if (span <= 0.0) return a.*field;
      const double f = (mach - a.mach) / span;
      return a.*field + f * (b.*field - a.*field);
    }
  }
  return table.back().*field;
}

void requireFinite(const char *key, double value, std::vector<std::string> &missing) {
  if (!std::isfinite(value) || value == 0.0) missing.emplace_back(key);
}

}  // namespace

double VehicleProfile::liftCoefficient(double mach) const {
  return interpolate(aero, mach, &AeroPoint::cl);
}

double VehicleProfile::dragCoefficient(double mach) const {
  return interpolate(aero, mach, &AeroPoint::cd);
}

double VehicleProfile::liftToDrag(double mach) const {
  const double cd = dragCoefficient(mach);
  if (cd <= 0.0) return 0.0;
  return liftCoefficient(mach) / cd;
}

bool VehicleProfile::validate(std::vector<std::string> &missing) const {
  if (name.empty()) missing.emplace_back("name");
  requireFinite("reference_area", referenceArea, missing);
  requireFinite("entry_aoa_deg", entryAoa, missing);
  requireFinite("entry_aoa_end_mach", entryAoaEndMach, missing);
  requireFinite("taem_aoa_deg", taemAoa, missing);
  requireFinite("max_dynamic_pressure", maxDynPressure, missing);
  requireFinite("max_load_factor", maxLoadFactor, missing);
  requireFinite("max_bank_deg", maxBankAngle, missing);
  requireFinite("max_bank_rate_dps", maxBankRate, missing);
  requireFinite("approach_speed", approachSpeed, missing);
  requireFinite("touchdown_speed", touchdownSpeed, missing);
  requireFinite("outer_glide_slope_deg", outerGlideSlope, missing);
  requireFinite("inner_glide_slope_deg", innerGlideSlope, missing);
  requireFinite("flare_altitude", flareAltitude, missing);
  requireFinite("hac_radius", hacRadius, missing);
  requireFinite("gear_down_altitude", gearDownAltitude, missing);
  if (aero.size() < 2) missing.emplace_back("[aero] (at least two rows)");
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
  profile.maxLoadFactor = nan;
  profile.maxBankAngle = nan;
  profile.maxBankRate = nan;
  profile.approachSpeed = nan;
  profile.touchdownSpeed = nan;
  profile.outerGlideSlope = nan;
  profile.innerGlideSlope = nan;
  profile.flareAltitude = nan;
  profile.hacRadius = nan;
  profile.gearDownAltitude = nan;

  std::string line;
  int lineNo = 0;
  bool inAero = false;

  while (std::getline(in, line)) {
    ++lineNo;
    const auto hash = line.find('#');
    if (hash != std::string::npos) line.erase(hash);
    const std::string text = trim(line);
    if (text.empty()) continue;

    if (text.front() == '[') {
      if (text == "[aero]") {
        inAero = true;
        continue;
      }
      error = "line " + std::to_string(lineNo) + ": unknown section " + text;
      return false;
    }

    if (inAero) {
      std::istringstream row(text);
      AeroPoint p;
      double aoaDeg = 0.0;
      if (!(row >> p.mach >> aoaDeg >> p.cl >> p.cd)) {
        error = "line " + std::to_string(lineNo) +
                ": expected 'mach aoa_deg cl cd' in [aero]";
        return false;
      }
      p.aoa = aoaDeg * kDegToRad;
      profile.aero.push_back(p);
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

    if (key == "reference_area") profile.referenceArea = v;
    else if (key == "entry_aoa_deg") profile.entryAoa = v * kDegToRad;
    else if (key == "entry_aoa_end_mach") profile.entryAoaEndMach = v;
    else if (key == "taem_aoa_deg") profile.taemAoa = v * kDegToRad;
    else if (key == "max_dynamic_pressure") profile.maxDynPressure = v;
    else if (key == "max_load_factor") profile.maxLoadFactor = v;
    else if (key == "max_bank_deg") profile.maxBankAngle = v * kDegToRad;
    else if (key == "max_bank_rate_dps") profile.maxBankRate = v * kDegToRad;
    else if (key == "approach_speed") profile.approachSpeed = v;
    else if (key == "touchdown_speed") profile.touchdownSpeed = v;
    else if (key == "outer_glide_slope_deg") profile.outerGlideSlope = v * kDegToRad;
    else if (key == "inner_glide_slope_deg") profile.innerGlideSlope = v * kDegToRad;
    else if (key == "flare_altitude") profile.flareAltitude = v;
    else if (key == "hac_radius") profile.hacRadius = v;
    else if (key == "gear_down_altitude") profile.gearDownAltitude = v;
    else {
      error = "line " + std::to_string(lineNo) + ": unknown key '" + key + "'";
      return false;
    }
  }

  std::sort(profile.aero.begin(), profile.aero.end(),
            [](const AeroPoint &a, const AeroPoint &b) { return a.mach < b.mach; });

  error.clear();
  return true;
}

}  // namespace deorb

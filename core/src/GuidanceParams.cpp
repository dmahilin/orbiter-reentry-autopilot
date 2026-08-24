#include "deorb/core/GuidanceParams.h"

#include <algorithm>
#include <cmath>

namespace deorb {

namespace {

void requireFinite(const char *key, double value, std::vector<std::string> &missing) {
  if (!std::isfinite(value) || value == 0.0) missing.emplace_back(key);
}

}  // namespace

double GuidanceParams::azimuthDeadband(double speed) const {
  const double vHigh = azimuthDeadbandHighV;
  const double vLow = azimuthDeadbandLowV;
  if (!(vHigh > vLow)) return azimuthDeadbandLow;
  if (speed >= vHigh) return azimuthDeadbandHigh;
  if (speed <= vLow) return azimuthDeadbandLow;
  const double f = (speed - vLow) / (vHigh - vLow);
  return azimuthDeadbandLow + f * (azimuthDeadbandHigh - azimuthDeadbandLow);
}

bool GuidanceParams::validate(std::vector<std::string> &missing) const {
  requireFinite("preentry_drag_threshold", preentryDragThreshold, missing);
  requireFinite("temp_c0", tempC0, missing);
  requireFinite("temp_c1", tempC1, missing);
  requireFinite("temp_c2", tempC2, missing);
  requireFinite("temp_break_velocity", tempBreakVelocity, missing);
  requireFinite("temp_d0", tempD0, missing);
  requireFinite("temp_d1", tempD1, missing);
  requireFinite("temp_d2", tempD2, missing);
  requireFinite("temp_end_velocity", tempEndVelocity, missing);
  requireFinite("equilibrium_ld_cos", equilibriumLdCos, missing);
  requireFinite("constant_drag_level", constantDragLevel, missing);
  requireFinite("transition_velocity", transitionVelocity, missing);
  requireFinite("taem_velocity", taemVelocity, missing);
  requireFinite("taem_drag", taemDrag, missing);
  requireFinite("taem_range", taemRange, missing);
  requireFinite("drag_gain", dragGain, missing);
  requireFinite("altrate_gain", altRateGain, missing);
  requireFinite("azimuth_deadband_high_deg", azimuthDeadbandHigh, missing);
  requireFinite("azimuth_deadband_low_deg", azimuthDeadbandLow, missing);
  requireFinite("azimuth_deadband_high_velocity", azimuthDeadbandHighV, missing);
  requireFinite("azimuth_deadband_low_velocity", azimuthDeadbandLowV, missing);
  requireFinite("min_profile_scale", minProfileScale, missing);
  requireFinite("max_profile_scale", maxProfileScale, missing);
  requireFinite("crossrange_margin", crossrangeMargin, missing);
  requireFinite("profile_scale_rate", profileScaleRate, missing);

  // Ordering the phases wrongly produces a guidance that never advances, and
  // the symptom is a vehicle that flies a reasonable-looking profile straight
  // past the runway. Catch it at load time instead.
  if (std::isfinite(tempEndVelocity) && std::isfinite(transitionVelocity) &&
      tempEndVelocity <= transitionVelocity) {
    missing.emplace_back("temp_end_velocity must exceed transition_velocity");
  }
  if (std::isfinite(transitionVelocity) && std::isfinite(taemVelocity) &&
      transitionVelocity <= taemVelocity) {
    missing.emplace_back("transition_velocity must exceed taem_velocity");
  }
  if (std::isfinite(minProfileScale) && std::isfinite(maxProfileScale) &&
      minProfileScale >= maxProfileScale) {
    missing.emplace_back("min_profile_scale must be below max_profile_scale");
  }
  if (std::isfinite(crossrangeMargin) && (crossrangeMargin <= 0.0 || crossrangeMargin > 1.0)) {
    missing.emplace_back("crossrange_margin must lie in (0, 1]");
  }
  return missing.empty();
}

}  // namespace deorb

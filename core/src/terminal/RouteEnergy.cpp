#include "deorb/core/terminal/RouteEnergy.h"

#include <algorithm>
#include <cmath>

namespace deorb {
namespace terminal {

namespace {

// Where in the band the plan wanted to sit.
//
// The same number the route selection aims at, and it has to be the same or the
// two would pull against each other: the planner would choose a route whose
// requirement sits at 0.30 and this loop would immediately start correcting
// towards something else. Stated once here and once in RouteBuilder, which is
// one place too many and should be shared when a third caller appears.
constexpr double kBandTarget = 0.30;

// The band error at which the brake is fully out.
//
// The band is the brake's own authority by construction - dissipationMost is
// what the route can shed WITH the brake - so an error of one whole band width
// is exactly the brake's range. Using a fraction of it as the saturation point
// means the loop reaches the stop before the plan is unflyable, which is what
// leaves the planner room to move the join first.
//
// CANDIDATE. Everything else in this file is geometry or the route's own
// pricing; this is the one tuning number and the harness should sweep it.
constexpr double kBrakeSaturation = 0.45;

// How much of the attitude range the energy loop may spend.
//
// The angle of attack is free below the hold Mach, and more of it is more drag,
// so it is a genuine energy lever - but it is also the thermal protection and
// the thing the pitch loop has to hold against a large moment. Half the range
// between the terminal attitude and the entry attitude, so the schedule still
// governs and this only trims.
//
// CANDIDATE, and deliberately timid: the brake is the designed lever for
// surplus and this is the help, not the plan. Measure before opening it up.
constexpr double kAttitudeShare = 0.5;

}  // namespace

void RouteEnergy::configure(const VehicleProfile &profile, const PlanetModel &planet) {
  (void)planet;
  vehicle_ = profile;
  ready_ = profile.entryAoa > 0.0 && profile.taemAoa > 0.0;
}

RouteEnergyState RouteEnergy::update(const plan::Route &route, double energyHeight, double mach,
                                     double scheduledAoa) const {
  RouteEnergyState s;
  s.aoa = scheduledAoa;
  if (!ready_ || !route.valid) return s;

  const double low = route.dissipationLeast;
  const double high = route.dissipationMost;
  const double span = high - low;
  if (!(span > 0.0)) return s;

  s.valid = true;

  // WHERE THE VEHICLE IS IN THE BAND, NOW.
  //
  // Above the terminal interface the band is a ground track and the route's own
  // length is what sits inside it, so the position does not move with the
  // energy and this loop has nothing to correct - the profile scale is the
  // entry's lever up there and it already has it. Below the interface the band
  // is an energy and the vehicle's own energy is what sits inside it, which is
  // the case this loop exists for.
  // ORIENTED THE WAY THE BUILDER ORIENTS IT, both ways round.
  //
  // Priced as a ground track the builder defines the position as
  // (longest - entryLength)/span - zero at the clean end, one at full drag -
  // and this computed (entryLength - shortest)/span, which is exactly one minus
  // that. The published number therefore read a surplus as a shortfall on the
  // entry-priced branch. Found by the review of 2026-09-01.
  s.bandPosition = route.pricedAsEntry ? (high - route.entryLength) / span
                                       : (energyHeight - low) / span;

  // Positive is surplus - carrying more than the plan allowed for - because
  // above the clean end means the brake has work to do. Priced as a track the
  // sense inverts, since a route LONGER than planned is the same complaint as
  // energy higher than planned; that is why the entry case is left alone rather
  // than sign-flipped here.
  s.error = route.pricedAsEntry ? 0.0 : (s.bandPosition - kBandTarget);

  // ABOVE THE HOLD MACH THIS LOOP HAS NOTHING AT ALL.
  //
  // Neither lever exists up there. The attitude is thermal protection - the
  // owner's hard limit - and the speedbrake spends the same pitch authority
  // that holds it, so offering the brake while refusing the attitude would be
  // taking with one hand what the limit protects with the other. An earlier
  // version computed the brake before this test and returned it anyway, and it
  // opened at 93 km and Mach 27.5.
  if (vehicle_.entryAoaHoldMach > 0.0 && mach >= vehicle_.entryAoaHoldMach) {
    s.aoa = scheduledAoa;
    s.speedbrake = 0.0;
    return s;
  }

  // THE BRAKE, which is the designed lever for surplus. Only for surplus: a
  // shortfall cannot be braked away and pretending otherwise would hide it.
  s.speedbrake = std::clamp(s.error / kBrakeSaturation, 0.0, 1.0);
  s.outOfBrake = s.speedbrake >= 1.0 && s.error > kBrakeSaturation;

  // More attitude is more drag at these speeds, so a surplus asks for more of
  // it and a shortfall for less, bounded by the schedule and by the two ends
  // the profile states. Trimmed rather than commanded: the schedule still says
  // where the attitude belongs and this moves it within half the range.
  // The trim's upper end is the attitude of MOST DRAG at this Mach, not the
  // entry attitude. On this vehicle's polar the drag coefficient peaks near
  // twenty degrees and then falls - at Mach 4, cd is 0.373 at twenty degrees
  // and 0.252 at forty - so trimming past the peak was spending pitch
  // authority to REDUCE drag while claiming to burn a surplus. Found by the
  // review of 2026-09-01.
  const double lowEnd = std::min(vehicle_.taemAoa, vehicle_.entryAoa);
  const double highEnd = std::max(vehicle_.taemAoa, vehicle_.entryAoa);
  double dragPeak = highEnd;
  double mostDrag = -1.0;
  for (int i = 0; i <= 20; ++i) {
    const double aoa = lowEnd + (highEnd - lowEnd) * static_cast<double>(i) / 20.0;
    const double cd = vehicle_.aero.drag(mach, aoa);
    if (cd > mostDrag) {
      mostDrag = cd;
      dragPeak = aoa;
    }
  }

  const double range = dragPeak - vehicle_.taemAoa;
  const double trim = kAttitudeShare * range * std::clamp(s.error / kBrakeSaturation, -1.0, 1.0);
  const double lowest = std::min(vehicle_.taemAoa, scheduledAoa);
  const double highest = std::max(dragPeak, scheduledAoa);
  s.aoa = std::clamp(scheduledAoa + trim, lowest, highest);
  return s;
}

}  // namespace terminal
}  // namespace deorb
